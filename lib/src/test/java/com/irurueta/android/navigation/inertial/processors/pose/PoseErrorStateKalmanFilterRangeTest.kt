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
 * Tests of the range update of [PoseErrorStateKalmanFilter]: `updateRange` and
 * `rangeInnovationStatistic`.
 */
class PoseErrorStateKalmanFilterRangeTest {

    @Test
    fun updateRange_whenOneDimensionalGeometry_equalsUpdatePosition() {
        val range = createCoupledFilter()
        val position = createCoupledFilter()
        // the line of sight is the north axis: H = (0 0 -1 0 0 ...) on the north position state
        val unit = doubleArrayOf(1.0, 0.0, 0.0)
        val variance = 0.04
        // a position update on the north component only (the other two are unobserved)
        val noise = Matrix(3, 3)
        noise.setElementAt(0, 0, variance)
        noise.setElementAt(1, 1, 1.0e12)
        noise.setElementAt(2, 2, 1.0e12)

        for (applyHeading in booleanArrayOf(false, true)) {
            val innovation = 0.07
            val expected = position.updatePosition(
                doubleArrayOf(innovation, 0.0, 0.0), 3, noise, applyHeading
            ).copyOf()
            val actual = range.updateRange(innovation, unit, variance, applyHeading).copyOf()

            assertArrayEquals(expected, actual, 1e-9)
            assertArrayEquals(covariance(position), covariance(range), 1e-9)
        }
    }

    @Test
    fun updateRange_whenRepeated_keepsCovarianceSymmetricAndPositiveSemiDefinite() {
        val filter = createCoupledFilter()
        val direction = doubleArrayOf(0.6, -0.48, 0.64)

        for (step in 0 until 50) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(1.0, -0.5, -9.8))
            val unit = rotate(direction, step * 0.3)
            filter.updateRange(0.02 * (step % 5 - 2), unit, 0.01, step % 2 == 0)
            assertSymmetric(filter)
        }

        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun updateRange_whenSeveralRangesAreAppliedSequentially_equalsBatchUpdate() {
        val sequential = createCoupledFilter()
        val units = arrayOf(
            doubleArrayOf(0.6, 0.8, 0.0),
            doubleArrayOf(-0.8, 0.6, 0.0),
            doubleArrayOf(0.0, 0.6, 0.8)
        )
        val innovations = doubleArrayOf(0.05, -0.03, 0.02)
        val variances = doubleArrayOf(0.04, 0.09, 0.01)

        // batch update with the 3-row measurement H and a diagonal R, with plain arrays
        val p = covariance(createCoupledFilter())
        val h = Array(3) { m ->
            DoubleArray(15).also { row ->
                for (k in 0 until 3) row[6 + k] = -units[m][k]
            }
        }
        val ph = Array(15) { i ->
            DoubleArray(3) { m ->
                var sum = 0.0
                for (a in 0 until 15) sum += p[i * 15 + a] * h[m][a]
                sum
            }
        }
        val s = Array(3) { i ->
            DoubleArray(3) { j ->
                var sum = if (i == j) variances[i] else 0.0
                for (a in 0 until 15) sum += h[i][a] * ph[a][j]
                sum
            }
        }
        val sInverse = invert3(s)
        val gain = Array(15) { i ->
            DoubleArray(3) { m ->
                var sum = 0.0
                for (n in 0 until 3) sum += ph[i][n] * sInverse[n][m]
                sum
            }
        }
        val expectedCorrections = DoubleArray(15) { i ->
            var sum = 0.0
            for (m in 0 until 3) sum += gain[i][m] * innovations[m]
            sum
        }
        // P - K S Kᵀ is the covariance of the optimal (unzeroed) gain
        val expectedCovariance = DoubleArray(225) { idx ->
            val i = idx / 15
            val j = idx % 15
            var sum = p[idx]
            for (m in 0 until 3) {
                for (n in 0 until 3) sum -= gain[i][m] * s[m][n] * gain[j][n]
            }
            sum
        }

        // after each update the nominal state is corrected, so the next innovation is
        // δz − H x̂ with x̂ the corrections accumulated so far
        val accumulated = DoubleArray(15)
        for (m in 0 until 3) {
            var hx = 0.0
            for (k in 0 until 3) hx -= units[m][k] * accumulated[6 + k]
            val c = sequential.updateRange(innovations[m] - hx, units[m], variances[m], true)
            for (i in 0 until 15) accumulated[i] += c[i]
        }

        assertArrayEquals(expectedCorrections, accumulated, 1e-9)
        assertArrayEquals(expectedCovariance, covariance(sequential), 1e-9)
    }

    @Test
    fun updateRange_whenPositiveInnovation_movesEstimatedPositionErrorAlongTheLineOfSight() {
        val filter = createFilter()
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        // measured range longer than predicted by 0.1 m: the true position is farther from the
        // point than the estimate, so the estimate error dp = p_hat - p is negative along u
        val corrections = filter.updateRange(0.1, unit, 0.0004, true)

        val expected = -SD_POSITION * SD_POSITION / (SD_POSITION * SD_POSITION + 0.0004) * 0.1
        assertEquals(expected, corrections[6], 1e-12)
        assertEquals(0.0, corrections[7], 1e-12)
        assertEquals(0.0, corrections[8], 1e-12)
        assertTrue(corrections[6] < 0.0)

        // the same range with a unit vector pointing the other way flips the correction
        val opposite = createFilter().updateRange(0.1, doubleArrayOf(-1.0, 0.0, 0.0), 0.0004, true)
        assertEquals(-expected, opposite[6], 1e-12)
    }

    @Test
    fun updateRange_whenHeadingGainIsNotApplied_headingIsNotCorrected() {
        val withHeading = createCoupledFilter()
        val withoutHeading = createCoupledFilter()
        val unit = doubleArrayOf(0.8, 0.6, 0.0)
        val initialVariance = withoutHeading.getCovarianceAt(2, 2)

        val consider = withoutHeading.updateRange(0.1, unit, 0.01, false)
        val corrected = withHeading.updateRange(0.1, unit, 0.01, true)

        assertEquals(0.0, consider[2], 0.0)
        assertEquals(initialVariance, withoutHeading.getCovarianceAt(2, 2), 1e-18)
        assertNotEquals(0.0, corrected[2], 0.0)
        assertTrue(withHeading.getCovarianceAt(2, 2) < initialVariance)
    }

    @Test
    fun updateRange_whenAugmentationIsActive_equalsUpdatePositionOnTheAugmentedStates() {
        val range = createAugmentedFilter()
        val position = createAugmentedFilter()
        val unit = doubleArrayOf(1.0, 0.0, 0.0)
        val noise = Matrix(3, 3)
        noise.setElementAt(0, 0, 0.04)
        noise.setElementAt(1, 1, 1.0e12)
        noise.setElementAt(2, 2, 1.0e12)

        range.updateRange(0.07, unit, 0.04, true)
        position.updatePosition(doubleArrayOf(0.07, 0.0, 0.0), 3, noise, true)

        val m = FilterAugmentation.MAX_COLUMNS
        val expectedCross = DoubleArray(15 * m)
        val actualCross = DoubleArray(15 * m)
        val columns = range.augmentation!!.columnCount
        position.augmentation!!.copyCrossCovarianceTo(expectedCross)
        range.augmentation!!.copyCrossCovarianceTo(actualCross)
        assertArrayEquals(
            expectedCross.copyOf(15 * columns), actualCross.copyOf(15 * columns), 1e-9
        )
        val expectedSigma = DoubleArray(m * m)
        val actualSigma = DoubleArray(m * m)
        position.augmentation!!.copyCovarianceTo(expectedSigma)
        range.augmentation!!.copyCovarianceTo(actualSigma)
        assertArrayEquals(
            expectedSigma.copyOf(columns * columns), actualSigma.copyOf(columns * columns), 1e-9
        )
        for (i in 0 until columns) {
            assertEquals(
                position.augmentation!!.estimates[i], range.augmentation!!.estimates[i], 1e-9
            )
        }
        assertArrayEquals(covariance(position), covariance(range), 1e-9)
    }

    @Test
    fun updateRange_whenInvalidArguments_throwsAndDoesNotModifyTheFilter() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        assertThrows(IllegalArgumentException::class.java) {
            filter.updateRange(Double.NaN, unit, 0.01, true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateRange(0.1, doubleArrayOf(1.0, 0.0), 0.01, true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateRange(0.1, doubleArrayOf(1.0, Double.NaN, 0.0), 0.01, true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateRange(0.1, unit, 0.0, true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.updateRange(0.1, unit, Double.POSITIVE_INFINITY, true)
        }

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun rangeInnovationStatistic_equalsHandComputedValue() {
        val filter = createFilter()
        val unit = doubleArrayOf(0.6, 0.0, 0.8)

        val statistic = filter.rangeInnovationStatistic(0.3, unit, 0.01)

        val s = SD_POSITION * SD_POSITION * (0.36 + 0.64) + 0.01
        assertEquals(0.09 / s, statistic, 1e-12)
    }

    @Test
    fun rangeInnovationStatistic_doesNotModifyTheFilter() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        filter.rangeInnovationStatistic(0.3, doubleArrayOf(0.6, 0.0, 0.8), 0.01)

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun rangeInnovationStatistic_equalsPositionInnovationStatisticOnOneDimension() {
        val filter = createCoupledFilter()
        val noise = Matrix(3, 3)
        noise.setElementAt(0, 0, 0.04)
        noise.setElementAt(1, 1, 1.0e12)
        noise.setElementAt(2, 2, 1.0e12)

        val range = filter.rangeInnovationStatistic(0.2, doubleArrayOf(1.0, 0.0, 0.0), 0.04)
        val position =
            filter.positionInnovationStatistic(doubleArrayOf(0.2, 0.0, 0.0), 3, noise)

        assertEquals(position, range, 1e-9)
    }

    @Test
    fun rangeInnovationStatistic_whenInvalidArguments_throwsIllegalArgumentException() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.rangeInnovationStatistic(0.1, doubleArrayOf(1.0, 0.0, 0.0), -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.rangeInnovationStatistic(Double.NaN, doubleArrayOf(1.0, 0.0, 0.0), 0.01)
        }
    }

    @Test
    fun updateRangeAndStatistic_whenCalled_doNotAllocate() {
        val filter = createCoupledFilter()
        val unit = doubleArrayOf(0.6, -0.48, 0.64)
        val augmented = createAugmentedFilter()
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            sink += filter.rangeInnovationStatistic(0.05, unit, 0.01)
            sink += filter.updateRange(0.01, unit, 0.01, true)[6]
            sink += filter.updateRange(-0.01, unit, 0.01, false)[7]
            sink += augmented.updateRange(0.01, unit, 0.01, true)[6]
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
    }

    @Test
    fun additionalAccelerationNoisePsd_addsToTheOneOfTheAccelerometerAndSurvivesReset() {
        val expected = PoseErrorStateKalmanFilter(
            S_RG, S_RA + 0.3, S_BAD, S_BGD,
            SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
        )
        val filter = createFilter()
        filter.additionalAccelerationNoisePsd = 0.3
        filter.reset()
        val force = doubleArrayOf(3.0, -2.0, -9.8)

        repeat(50) {
            expected.predict(0.01, Quaternion(), force)
            filter.predict(0.01, Quaternion(), force)
        }

        assertArrayEquals(covariance(expected), covariance(filter), 1e-12)
    }

    @Test
    fun reinitialiseHorizontalCovariance_makesThoseStatesLargeAndIndependentAndKeepsTheRest() {
        val filter = createAugmentedFilter()
        val before = covariance(filter)

        filter.reinitialiseHorizontalCovariance(4.0, 3.0, 0.05)

        val after = covariance(filter)
        // north and east of attitude (0), velocity (3) and position (6)
        val replaced = mapOf(0 to 0.05, 1 to 0.05, 3 to 3.0, 4 to 3.0, 6 to 4.0, 7 to 4.0)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                val sd = replaced[i]
                val expected = when {
                    i == j && sd != null -> maxOf(before[i * 15 + i], sd * sd)
                    sd != null || j in replaced -> 0.0
                    else -> before[i * 15 + j]
                }
                assertEquals("$i, $j", expected, after[i * 15 + j], 1e-15)
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun reinitialiseHorizontalCovariance_neverReducesAVariance() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        filter.reinitialiseHorizontalCovariance(0.0, 0.0, 0.0)

        val after = covariance(filter)
        for (i in 0 until 15) {
            assertEquals(before[i * 16], after[i * 16], 1e-15)
        }
    }

    @Test
    fun reinitialiseHorizontalCovariance_whenInvalid_throwsAndKeepsTheCovariance() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        for (invalid in doubleArrayOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialiseHorizontalCovariance(invalid, 1.0, 1.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialiseHorizontalCovariance(1.0, invalid, 1.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialiseHorizontalCovariance(1.0, 1.0, invalid)
            }
        }
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    private fun createFilter() = PoseErrorStateKalmanFilter(
        S_RG, S_RA, S_BAD, S_BGD,
        SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
    )

    /**
     * Filter propagated for 1 s under a horizontal specific force, which correlates the heading
     * error with the velocity and position errors.
     */
    private fun createCoupledFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(200) { filter.predict(0.005, attitude, force) }
        return filter
    }

    /** Coupled filter with a start clone and a path state taken half way. */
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

    /** `P` is positive semi-definite when its scaled Cholesky-like sweep finds no negative pivot. */
    private fun assertPositiveSemiDefinite(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        val scale = DoubleArray(15)
        for (i in 0 until 15) {
            assertTrue("variance $i is negative", p[i * 15 + i] >= 0.0)
            scale[i] = if (p[i * 15 + i] > 0.0) 1.0 / sqrt(p[i * 15 + i]) else 1.0
        }
        // x^T C x >= 0 for many deterministic directions of the correlation matrix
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

    private fun rotate(v: DoubleArray, angle: Double): DoubleArray {
        val c = kotlin.math.cos(angle)
        val s = kotlin.math.sin(angle)
        return doubleArrayOf(c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])
    }

    private fun invert3(a: Array<DoubleArray>): Array<DoubleArray> {
        val det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
                a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
        val result = Array(3) { DoubleArray(3) }
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val r1 = (j + 1) % 3
                val r2 = (j + 2) % 3
                val c1 = (i + 1) % 3
                val c2 = (i + 2) % 3
                result[i][j] = (a[r1][c1] * a[r2][c2] - a[r1][c2] * a[r2][c1]) / det
            }
        }
        return result
    }

    private companion object {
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
