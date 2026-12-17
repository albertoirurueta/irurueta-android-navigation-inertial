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

import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.algebra.CholeskyDecomposer
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of `updateHorizontalVelocity` and `horizontalVelocityInnovationStatistic` of
 * [PoseErrorStateKalmanFilter].
 */
class PoseErrorStateKalmanFilterHorizontalVelocityTest {

    @Test
    fun updateHorizontalVelocity_whenCompared_matchesDenseEquationsRestrictedToTheStates() {
        val heading = 0.7
        val filter = createCoupledFilter()
        val p = covariance(filter)

        val corrections = filter.updateHorizontalVelocity(
            cos(heading), sin(heading), 0.2, -0.1, 0.04, 0.09
        ).copyOf()

        assertDense(p, heading, 0.2, -0.1, 0.04, 0.09, corrections, covariance(filter))
    }

    @Test
    fun updateHorizontalVelocity_whenDirectionDependsOnTheHeading_matchesDenseEquations() {
        for (filter in listOf(createCoupledFilter(), createAugmentedFilter(), createOffsetFilter())) {
            val heading = 0.7
            filter.addAlignmentUncertainty(0.2, 3.0, 2.0, 1.0, 0.8, 0.5)
            val p = covariance(filter)

            val statistic = filter.horizontalVelocityInnovationStatistic(
                cos(heading), sin(heading), 0.2, -0.1, 0.04, 0.09, 1.4
            )
            assertArrayEquals(p, covariance(filter), 0.0)
            val corrections = filter.updateHorizontalVelocity(
                cos(heading), sin(heading), 0.2, -0.1, 0.04, 0.09, 1.4
            ).copyOf()

            assertTrue(statistic > 0.0)
            assertDense(p, heading, 0.2, -0.1, 0.04, 0.09, corrections, covariance(filter), 1.4)
            assertSymmetric(filter)
            assertPositiveSemiDefinite(filter)
        }
    }

    @Test
    fun updateHorizontalVelocity_whenDirectionDependsOnTheHeading_correlatesVelocityAndHeading() {
        // the velocity is unknown, so all that is known of it comes from the measurement
        val filter = PoseErrorStateKalmanFilter(
            S_RG, S_RA, S_BAD, S_BGD,
            SD_ATTITUDE, 1000.0, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
        )
        filter.addAlignmentUncertainty(0.3, 0.0, 0.0, 0.0, 0.0, 0.0)

        // along axis = north: a heading error moves the measured velocity to the east
        repeat(200) { filter.updateHorizontalVelocity(1.0, 0.0, 0.0, 0.0, 1e-4, 1e-4, 1.4) }

        val heading = filter.getCovarianceAt(2, 2)
        assertEquals(1.4 * heading, filter.getCovarianceAt(EAST_VELOCITY, 2), 1e-3 * heading)
        assertEquals(1.96 * heading, filter.getCovarianceAt(EAST_VELOCITY, EAST_VELOCITY), 1e-3 * heading)
        assertEquals(0.0, filter.getCovarianceAt(NORTH_VELOCITY, 2), 1e-12)
    }

    @Test
    fun updateHorizontalVelocity_whenAlongAxisIsNotNormalised_isNormalised() {
        val a = createCoupledFilter()
        val b = createCoupledFilter()

        val x = a.updateHorizontalVelocity(0.6, 0.8, 0.2, 0.1, 0.04, 0.09).copyOf()
        val y = b.updateHorizontalVelocity(6.0, 8.0, 0.2, 0.1, 0.04, 0.09).copyOf()

        assertArrayEquals(x, y, 1e-12)
        assertArrayEquals(covariance(a), covariance(b), 1e-12)
    }

    @Test
    fun updateHorizontalVelocity_whenAlongOnly_correctsTheAlongVelocityAndLeavesAcrossAlone() {
        // across variance huge: only the along component is observed (along axis = north)
        val filter = createFilter()

        val corrections = filter.updateHorizontalVelocity(1.0, 0.0, 0.3, 0.0, 0.01, 1.0e12).copyOf()

        val gain = SD_VELOCITY * SD_VELOCITY / (SD_VELOCITY * SD_VELOCITY + 0.01)
        assertEquals(-gain * 0.3, corrections[NORTH_VELOCITY], 1e-9)
        assertEquals(0.0, corrections[EAST_VELOCITY], 1e-9)
        assertEquals(SD_VELOCITY * SD_VELOCITY * (1 - gain), filter.getCovarianceAt(3, 3), 1e-9)
        assertEquals(SD_VELOCITY * SD_VELOCITY, filter.getCovarianceAt(4, 4), 1e-7)
    }

    @Test
    fun updateHorizontalVelocity_whenAcrossOnly_correctsTheAcrossVelocityAndLeavesAlongAlone() {
        // along axis = north, across = east
        val filter = createFilter()

        val corrections = filter.updateHorizontalVelocity(1.0, 0.0, 0.0, 0.3, 1.0e12, 0.01).copyOf()

        val gain = SD_VELOCITY * SD_VELOCITY / (SD_VELOCITY * SD_VELOCITY + 0.01)
        assertEquals(0.0, corrections[NORTH_VELOCITY], 1e-9)
        assertEquals(-gain * 0.3, corrections[EAST_VELOCITY], 1e-9)
    }

    @Test
    fun updateHorizontalVelocity_whenCoupled_doesNotCorrectTheConsiderStates() {
        val filter = createCoupledFilter()

        val corrections = filter.updateHorizontalVelocity(0.3, 0.9, 0.2, 0.1, 0.01, 0.01).copyOf()

        for (i in 0 until 15) {
            if (i < 3 || i >= 9) {
                assertEquals("state $i", 0.0, corrections[i], 0.0)
            }
        }
        assertNotEquals(0.0, corrections[6], 0.0)
        assertNotEquals(0.0, corrections[3], 0.0)
    }

    @Test
    fun updateHorizontalVelocity_whenRepeated_keepsCovarianceSymmetricAndPositiveSemiDefinite() {
        val filter = createCoupledFilter()

        for (step in 0 until 100) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(1.0, -0.5, -9.8))
            filter.updateHorizontalVelocity(
                cos(0.1 * step), sin(0.1 * step), 0.02 * (step % 5 - 2), 0.01 * (step % 3 - 1),
                0.01, 0.04
            )
            assertSymmetric(filter)
        }

        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun horizontalVelocityInnovationStatistic_whenCalled_returnsNisAndKeepsTheState() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val heading = 1.1
        // S = P[v, v] + R in the north-east frame
        val p = before
        val un = cos(heading)
        val ue = sin(heading)
        val rnn = 0.04 * un * un + 0.09 * ue * ue
        val ree = 0.04 * ue * ue + 0.09 * un * un
        val rne = (0.04 - 0.09) * un * ue
        val s00 = p[3 * 15 + 3] + rnn
        val s01 = p[3 * 15 + 4] + rne
        val s11 = p[4 * 15 + 4] + ree
        val zn = 0.2 * un + 0.1 * ue
        val ze = 0.2 * ue - 0.1 * un
        val det = s00 * s11 - s01 * s01
        val expected = (s11 * zn * zn - 2 * s01 * zn * ze + s00 * ze * ze) / det

        val statistic = filter.horizontalVelocityInnovationStatistic(un, ue, 0.2, -0.1, 0.04, 0.09)

        assertEquals(expected, statistic, 1e-9 * expected)
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun horizontalVelocityInnovationStatistic_whenVariancesAreTiny_returnsPositiveValue() {
        val filter = createFilter()
        assertTrue(
            filter.horizontalVelocityInnovationStatistic(1.0, 0.0, 0.1, 0.1, 1.0e-6, 1.0e-6) > 0.0
        )
    }

    @Test
    fun horizontalVelocityUpdates_whenInvalidArguments_throwAndLeaveTheStateUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val cases = listOf(
            doubleArrayOf(Double.NaN, 1.0, 0.1, 0.1, 0.1, 0.1),
            doubleArrayOf(1.0, Double.POSITIVE_INFINITY, 0.1, 0.1, 0.1, 0.1),
            doubleArrayOf(0.0, 0.0, 0.1, 0.1, 0.1, 0.1),
            doubleArrayOf(1.0, 0.0, Double.NaN, 0.1, 0.1, 0.1),
            doubleArrayOf(1.0, 0.0, 0.1, Double.NaN, 0.1, 0.1),
            doubleArrayOf(1.0, 0.0, 0.1, 0.1, 0.0, 0.1),
            doubleArrayOf(1.0, 0.0, 0.1, 0.1, 0.1, -1.0),
            doubleArrayOf(1.0, 0.0, 0.1, 0.1, Double.NaN, 0.1),
            doubleArrayOf(1.0, 0.0, 0.1, 0.1, 0.1, Double.POSITIVE_INFINITY)
        )

        for (c in cases) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateHorizontalVelocity(c[0], c[1], c[2], c[3], c[4], c[5])
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.horizontalVelocityInnovationStatistic(c[0], c[1], c[2], c[3], c[4], c[5])
            }
        }

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun horizontalVelocityUpdates_whenCalled_doNotAllocate() {
        val filter = createCoupledFilter()
        val augmented = createAugmentedFilter()
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            sink += filter.horizontalVelocityInnovationStatistic(0.6, 0.8, 0.05, 0.02, 0.01, 0.01)
            sink += filter.updateHorizontalVelocity(0.6, 0.8, 0.01, 0.01, 0.01, 0.01)[6]
            sink += augmented.updateHorizontalVelocity(0.6, 0.8, 0.01, 0.01, 0.01, 0.01)[6]
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
    }

    @Test
    fun updateHorizontalVelocity_whenAugmented_keepsFilterStatesAsWithoutAugmentation() {
        val augmented = createAugmentedFilter()
        val plain = createCoupledPlainFilter()

        val a = augmented.updateHorizontalVelocity(0.6, 0.8, 0.2, 0.1, 0.04, 0.09).copyOf()
        val b = plain.updateHorizontalVelocity(0.6, 0.8, 0.2, 0.1, 0.04, 0.09).copyOf()

        assertArrayEquals(b, a, 1e-12)
        assertArrayEquals(covariance(plain), covariance(augmented), 1e-12)
        assertTrue(augmented.augmentedCorrections.any { it != 0.0 })
    }

    @Test
    fun updateHorizontalVelocity_whenAugmentedAndRepeated_keepsTheJointCovarianceFinite() {
        val filter = createAugmentedFilter()

        for (step in 0 until 50) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(1.0, -0.5, -9.8))
            filter.updateHorizontalVelocity(0.6, 0.8, 0.02 * (step % 5 - 2), 0.0, 0.01, 0.04)
            assertSymmetric(filter)
        }

        assertPositiveSemiDefinite(filter)
        assertTrue(filter.getAugmentedVariance().isFinite())
    }

    @Test
    fun updateHorizontalVelocity_whenRangeOffsetsAreEstimated_updatesThemAndKeepsFilterStates() {
        val offsets = createOffsetFilter()
        val before = covariance(offsets)

        val corrections = offsets.updateHorizontalVelocity(0.6, 0.8, 0.2, 0.1, 0.04, 0.09).copyOf()

        assertDense(before, atan2(0.8, 0.6), 0.2, 0.1, 0.04, 0.09, corrections, covariance(offsets))
        assertNotEquals(0.0, offsets.rangeOffsetOf(7), 0.0)
        assertSymmetric(offsets)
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
     * Checks a horizontal velocity update against the dense Joseph form computed with plain
     * arrays: `H = −[e_vN e_vE]ᵀ + v c e_ψᵀ`, `K = P Hᵀ S⁻¹` restricted to velocity and position.
     */
    private fun assertDense(
        p: DoubleArray,
        heading: Double,
        along: Double,
        across: Double,
        alongVariance: Double,
        acrossVariance: Double,
        corrections: DoubleArray,
        actualCovariance: DoubleArray,
        headingSpeed: Double = 0.0
    ) {
        val un = cos(heading)
        val ue = sin(heading)
        val r = arrayOf(
            doubleArrayOf(
                alongVariance * un * un + acrossVariance * ue * ue,
                (alongVariance - acrossVariance) * un * ue
            ),
            doubleArrayOf(
                (alongVariance - acrossVariance) * un * ue,
                alongVariance * ue * ue + acrossVariance * un * un
            )
        )
        val z = doubleArrayOf(along * un - across * ue, along * ue + across * un)
        val h = Array(2) { DoubleArray(15) }
        h[0][3] = -1.0
        h[1][4] = -1.0
        h[0][2] = -headingSpeed * ue
        h[1][2] = headingSpeed * un
        val pht = Array(15) { i -> DoubleArray(2) { m -> (0 until 15).sumOf { p[i * 15 + it] * h[m][it] } } }
        val s = Array(2) { m -> DoubleArray(2) { n -> (0 until 15).sumOf { h[m][it] * pht[it][n] } + r[m][n] } }
        val det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
        val inverse = arrayOf(
            doubleArrayOf(s[1][1] / det, -s[0][1] / det), doubleArrayOf(-s[1][0] / det, s[0][0] / det)
        )
        val k = Array(15) { i ->
            DoubleArray(2) { m ->
                if (i in 3..8) pht[i][0] * inverse[0][m] + pht[i][1] * inverse[1][m] else 0.0
            }
        }
        for (i in 0 until 15) {
            assertEquals(k[i][0] * z[0] + k[i][1] * z[1], corrections[i], 1e-10)
        }
        // A = I − K H
        val a = Array(15) { i ->
            DoubleArray(15) { j ->
                (if (i == j) 1.0 else 0.0) - k[i][0] * h[0][j] - k[i][1] * h[1][j]
            }
        }
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                var sum = 0.0
                for (m in 0 until 2) {
                    for (n in 0 until 2) {
                        sum += k[i][m] * r[m][n] * k[j][n]
                    }
                }
                for (m in 0 until 15) {
                    for (n in 0 until 15) {
                        sum += a[i][m] * p[m * 15 + n] * a[j][n]
                    }
                }
                assertEquals(sum, actualCovariance[i * 15 + j], 1e-10)
            }
        }
    }

    private fun covariance(filter: PoseErrorStateKalmanFilter): DoubleArray {
        val result = DoubleArray(15 * 15)
        filter.getCovariance(result)
        return result
    }

    private fun assertSymmetric(filter: PoseErrorStateKalmanFilter) {
        val p = Matrix(15, 15)
        p.setSubmatrix(0, 0, 14, 14, covariance(filter))
        assertTrue("covariance is not symmetric", Utils.isSymmetric(p, 0.0))
    }

    /**
     * Checks that the covariance is positive semi-definite with a Cholesky decomposition of the
     * correlation matrix, which does not depend on the units of the states. The decomposition needs
     * a strictly positive definite matrix, so a rounding margin is added to the diagonal.
     */
    private fun assertPositiveSemiDefinite(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        val correlation = Matrix(15, 15)
        for (i in 0 until 15) {
            assertTrue("variance $i is negative", p[i * 15 + i] >= 0.0)
            for (j in 0 until 15) {
                val scale = sqrt(p[i * 15 + i] * p[j * 15 + j])
                val value = if (scale > 0.0) p[i * 15 + j] / scale else p[i * 15 + j]
                correlation.setElementAt(i, j, if (i == j) value + ROUNDING_MARGIN else value)
            }
        }
        val decomposer = CholeskyDecomposer(correlation)
        decomposer.decompose()
        assertTrue("covariance is not positive semi-definite", decomposer.isSPD)
    }

    private companion object {
        /** Margin of the correlation matrix for the rounding of a semi-definite covariance. */
        const val ROUNDING_MARGIN = 1e-9
        const val NORTH_VELOCITY = 3
        const val EAST_VELOCITY = 4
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
