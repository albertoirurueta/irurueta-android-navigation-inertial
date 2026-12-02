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

package com.irurueta.android.navigation.inertial.processors.attitude.kalman

import com.irurueta.algebra.Matrix
import org.junit.Assert
import org.junit.Test

class ExternalAccelerationCovarianceMatrixEstimatorTest {

    /** Minimal concrete estimator exposing the protected helper of the base class. */
    private class TestEstimator(sigma: Double = DEFAULT_SIGMA) :
        ExternalAccelerationCovarianceMatrixEstimator(sigma) {
        override fun estimate() {
            computePartialAccelerometerResidualCovarianceMatrix()
        }
    }

    @Test
    fun constants_haveExpectedValues() {
        Assert.assertEquals(
            0.015,
            ExternalAccelerationCovarianceMatrixEstimator
                .DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            0.0
        )
        Assert.assertEquals(
            9,
            ExternalAccelerationCovarianceMatrixEstimator.KALMAN_FILTER_DYNAMIC_PARAMETERS
        )
    }

    @Test
    fun constructor_returnsZeroMatricesOfExpectedSize() {
        val estimator = TestEstimator()

        Assert.assertEquals(DEFAULT_SIGMA, estimator.accelerometerNoiseStandardDeviation, 0.0)
        assertZero(estimator.kalmanErrorCovPostPredicted, 9, 9)
        assertZero(estimator.ha, 3, 9)
        assertZero(estimator.qab, 3, 3)
        assertZero(estimator.partialAccelerometerResidualCovarianceMatrix, 3, 3)
        Assert.assertEquals(9, estimator.haTransposed.rows)
        Assert.assertEquals(3, estimator.haTransposed.columns)
    }

    @Test
    fun kalmanErrorCovPostPredicted_whenValid_copiesValues() {
        val estimator = TestEstimator()
        val value = Matrix.identity(9, 9)
        estimator.kalmanErrorCovPostPredicted = value

        Assert.assertEquals(value, estimator.kalmanErrorCovPostPredicted)
        Assert.assertNotSame(value, estimator.kalmanErrorCovPostPredicted)
    }

    @Test
    fun kalmanErrorCovPostPredicted_whenInvalidSize_throwsIllegalArgumentException() {
        val estimator = TestEstimator()
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.kalmanErrorCovPostPredicted = Matrix(8, 9)
        }
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.kalmanErrorCovPostPredicted = Matrix(9, 8)
        }
    }

    @Test
    fun ha_whenValid_copiesValues() {
        val estimator = TestEstimator()
        val value = Matrix(3, 9)
        value.setElementAt(1, 4, 2.0)
        estimator.ha = value

        Assert.assertEquals(value, estimator.ha)
        Assert.assertNotSame(value, estimator.ha)
    }

    @Test
    fun ha_whenInvalidSize_throwsIllegalArgumentException() {
        val estimator = TestEstimator()
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.ha = Matrix(2, 9)
        }
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.ha = Matrix(3, 8)
        }
    }

    @Test
    fun computePartialResidualCovariance_whenZeroState_returnsNoiseCovariance() {
        val estimator = TestEstimator(0.1)
        estimator.estimate()

        // Ra = sigma^2 * I
        val expected = Matrix.identity(3, 3)
        expected.multiplyByScalar(0.01)
        Assert.assertTrue(
            expected.equals(estimator.partialAccelerometerResidualCovarianceMatrix, ABSOLUTE_ERROR)
        )
    }

    @Test
    fun computePartialResidualCovariance_whenHaSelectsErrorBlock_returnsPBlockPlusNoise() {
        // Ground truth: with Ha = [I3 0 0], Ha * P * Ha' = upper-left 3x3 block of P.
        val estimator = TestEstimator(0.1)
        val ha = Matrix(3, 9)
        for (i in 0 until 3) {
            ha.setElementAt(i, i, 1.0)
        }
        val p = Matrix(9, 9)
        for (i in 0 until 9) {
            for (j in 0 until 9) {
                p.setElementAt(i, j, 1.0 / (1.0 + i + j))
            }
        }
        estimator.ha = ha
        estimator.kalmanErrorCovPostPredicted = p
        estimator.estimate()

        val result = estimator.partialAccelerometerResidualCovarianceMatrix
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val expected = 1.0 / (1.0 + i + j) + if (i == j) 0.01 else 0.0
                Assert.assertEquals(expected, result.getElementAt(i, j), ABSOLUTE_ERROR)
            }
        }
        // transposed helper is updated
        Assert.assertEquals(1.0, estimator.haTransposed.getElementAt(2, 2), 0.0)
        Assert.assertEquals(0.0, estimator.haTransposed.getElementAt(3, 0), 0.0)
    }

    @Test
    fun circularShiftByOneColumn_shiftsToTheRight() {
        val matrix = Matrix(2, 3)
        // matrix = [[1 3 5],[2 4 6]]
        matrix.setElementAt(0, 0, 1.0)
        matrix.setElementAt(1, 0, 2.0)
        matrix.setElementAt(0, 1, 3.0)
        matrix.setElementAt(1, 1, 4.0)
        matrix.setElementAt(0, 2, 5.0)
        matrix.setElementAt(1, 2, 6.0)

        ExternalAccelerationCovarianceMatrixEstimator.circularShiftByOneColumn(matrix)

        // expected [[5 1 3],[6 2 4]]
        Assert.assertEquals(5.0, matrix.getElementAt(0, 0), 0.0)
        Assert.assertEquals(1.0, matrix.getElementAt(0, 1), 0.0)
        Assert.assertEquals(3.0, matrix.getElementAt(0, 2), 0.0)
        Assert.assertEquals(6.0, matrix.getElementAt(1, 0), 0.0)
        Assert.assertEquals(2.0, matrix.getElementAt(1, 1), 0.0)
        Assert.assertEquals(4.0, matrix.getElementAt(1, 2), 0.0)
    }

    private fun assertZero(matrix: Matrix, rows: Int, columns: Int) {
        Assert.assertEquals(rows, matrix.rows)
        Assert.assertEquals(columns, matrix.columns)
        for (i in 0 until rows) {
            for (j in 0 until columns) {
                Assert.assertEquals(0.0, matrix.getElementAt(i, j), 0.0)
            }
        }
    }

    private companion object {
        const val DEFAULT_SIGMA = 0.015
        const val ABSOLUTE_ERROR = 1e-12
    }
}
