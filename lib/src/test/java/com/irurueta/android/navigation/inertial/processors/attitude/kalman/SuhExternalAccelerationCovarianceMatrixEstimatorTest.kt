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
import com.irurueta.algebra.Utils
import com.irurueta.statistics.UniformRandomizer
import org.junit.Assert
import org.junit.Test

class SuhExternalAccelerationCovarianceMatrixEstimatorTest {

    @Test
    fun constructor_whenDefault_returnsExpectedValues() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()

        Assert.assertEquals(
            SuhExternalAccelerationCovarianceMatrixEstimator
                .DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            estimator.accelerometerNoiseStandardDeviation,
            0.0
        )
        Assert.assertEquals(3, estimator.accelerometerResiduals.rows)
        Assert.assertEquals(3, estimator.accelerometerResiduals.columns)
        assertQab(estimator, 0.0, 0.0, 0.0)
    }

    @Test
    fun accelerometerResiduals_whenInvalidSize_throwsIllegalArgumentException() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.accelerometerResiduals = Matrix(2, 3)
        }
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.accelerometerResiduals = Matrix(3, 2)
        }
    }

    @Test
    fun accelerometerResiduals_whenValid_copiesValues() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        val residuals = Matrix.identity(3, 3)
        estimator.accelerometerResiduals = residuals

        Assert.assertEquals(residuals, estimator.accelerometerResiduals)
        Assert.assertNotSame(residuals, estimator.accelerometerResiduals)
    }

    @Test
    fun estimate_whenStaticResidualsAreZero_returnsMinimumCovariance() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        repeat(5) { estimator.estimate() }

        assertQab(estimator, 0.0, 0.0, 0.0)
    }

    @Test
    fun estimate_whenResidualsAtNoiseLevel_returnsMinimumCovariance() {
        val sigma = 0.015
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator(sigma)
        val randomizer = UniformRandomizer()
        repeat(20) {
            val residuals = Matrix(3, 3)
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    residuals.setElementAt(i, j, randomizer.nextDouble(-sigma, sigma))
                }
            }
            estimator.accelerometerResiduals = residuals
            estimator.estimate()

            assertQab(estimator, 0.0, 0.0, 0.0)
        }
    }

    @Test
    fun estimate_whenLargeDynamicAcceleration_inflatesCovarianceAlongResidualAxis() {
        val sigma = 0.015
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator(sigma)
        // all residuals are 5 m/s^2 along x: U = 25 * e_x * e_x', lambda = (25, 0, 0)
        val residuals = Matrix(3, 3)
        for (j in 0 until 3) {
            residuals.setElementAt(0, j, 5.0)
        }
        estimator.accelerometerResiduals = residuals

        estimator.estimate()

        // ground truth: Qab = (lambda - mu) * u u' = (25 - sigma^2) along x, 0 elsewhere
        assertQab(estimator, 25.0 - sigma * sigma, 0.0, 0.0)
        Assert.assertTrue(estimator.qab.getElementAt(0, 0) > 10.0)
    }

    @Test
    fun estimate_whenDynamicAccelerationOnTwoAxes_inflatesBothDirections() {
        val sigma = 0.015
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator(sigma)
        // residual columns: (6,0,0), (0,3,0), (0,0,0); U = diag(12, 3, 0)
        val residuals = Matrix(3, 3)
        residuals.setElementAt(0, 0, 6.0)
        residuals.setElementAt(1, 1, 3.0)
        estimator.accelerometerResiduals = residuals

        estimator.estimate()

        assertQab(estimator, 12.0 - sigma * sigma, 3.0 - sigma * sigma, 0.0)
    }

    @Test
    fun estimate_afterDynamicAccelerationEnds_returnsToMinimumCovariance() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        val residuals = Matrix(3, 3)
        for (j in 0 until 3) {
            residuals.setElementAt(0, j, 5.0)
        }
        estimator.accelerometerResiduals = residuals
        estimator.estimate()
        Assert.assertTrue(estimator.qab.getElementAt(0, 0) > 1.0)

        estimator.reset()
        // history of previous lambdas is kept for M2 + 1 estimations, but the current
        // contribution is zero (scale clipped at 0) so output is already minimum
        repeat(4) {
            estimator.estimate()
            assertQab(estimator, 0.0, 0.0, 0.0)
        }
    }

    @Test
    fun reset_zeroesResiduals() {
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        estimator.accelerometerResiduals = Matrix.identity(3, 3)

        estimator.reset()

        for (i in 0 until 3) {
            for (j in 0 until 3) {
                Assert.assertEquals(0.0, estimator.accelerometerResiduals.getElementAt(i, j), 0.0)
            }
        }
    }

    @Test
    fun estimate_outputIsSymmetricPositiveSemidefinite() {
        val randomizer = UniformRandomizer()
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator()
        repeat(50) {
            val residuals = Matrix(3, 3)
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    residuals.setElementAt(i, j, randomizer.nextDouble(-8.0, 8.0))
                }
            }
            estimator.accelerometerResiduals = residuals
            estimator.estimate()

            val qab = estimator.qab
            Assert.assertTrue(Utils.isSymmetric(qab, 1e-9))
            repeat(10) {
                val x = Matrix(3, 1)
                for (i in 0 until 3) {
                    x.setElementAtIndex(i, randomizer.nextDouble(-1.0, 1.0))
                }
                val q = x.transposeAndReturnNew().multiplyAndReturnNew(qab)
                    .multiplyAndReturnNew(x).getElementAtIndex(0)
                Assert.assertTrue(q >= -1e-9)
            }
        }
    }

    /** Checks qab is diag(dx, dy, dz) (the residual axes used in these tests are axis aligned). */
    private fun assertQab(
        estimator: SuhExternalAccelerationCovarianceMatrixEstimator,
        dx: Double,
        dy: Double,
        dz: Double
    ) {
        val expected = doubleArrayOf(dx, dy, dz)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                Assert.assertEquals(
                    if (i == j) expected[i] else 0.0,
                    estimator.qab.getElementAt(i, j),
                    1e-9
                )
            }
        }
    }
}
