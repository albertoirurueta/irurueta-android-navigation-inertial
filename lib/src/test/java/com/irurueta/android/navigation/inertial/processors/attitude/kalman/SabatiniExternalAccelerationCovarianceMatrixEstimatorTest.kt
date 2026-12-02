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
import kotlin.math.sqrt

class SabatiniExternalAccelerationCovarianceMatrixEstimatorTest {

    @Test
    fun constructor_whenDefault_returnsExpectedValues() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()

        Assert.assertEquals(
            ExternalAccelerationCovarianceMatrixEstimator
                .DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            estimator.accelerometerNoiseStandardDeviation,
            0.0
        )
        Assert.assertEquals(
            SabatiniExternalAccelerationCovarianceMatrixEstimator.EARTH_GRAVITY,
            estimator.gravity,
            0.0
        )
        Assert.assertEquals(
            SabatiniExternalAccelerationCovarianceMatrixEstimator.DEFAULT_EPSILON,
            estimator.epsilon,
            0.0
        )
        Assert.assertEquals(
            SabatiniExternalAccelerationCovarianceMatrixEstimator.DEFAULT_S,
            estimator.s,
            0.0
        )
        Assert.assertEquals(3, estimator.bodyAccelerationMatrix.rows)
        Assert.assertEquals(1, estimator.bodyAccelerationMatrix.columns)
    }

    @Test
    fun constructor_whenCustomNoise_keepsValue() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator(0.5)
        Assert.assertEquals(0.5, estimator.accelerometerNoiseStandardDeviation, 0.0)
    }

    @Test
    fun bodyAccelerationMatrix_whenInvalidSize_throwsIllegalArgumentException() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.bodyAccelerationMatrix = Matrix(2, 1)
        }
        Assert.assertThrows(IllegalArgumentException::class.java) {
            estimator.bodyAccelerationMatrix = Matrix(3, 2)
        }
    }

    @Test
    fun gravityAndEpsilon_whenNegative_throwIllegalArgumentException() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        Assert.assertThrows(IllegalArgumentException::class.java) { estimator.gravity = -1.0 }
        Assert.assertThrows(IllegalArgumentException::class.java) { estimator.epsilon = -1.0 }

        estimator.gravity = 0.0
        estimator.epsilon = 0.0
        Assert.assertEquals(0.0, estimator.gravity, 0.0)
        Assert.assertEquals(0.0, estimator.epsilon, 0.0)
    }

    @Test
    fun estimate_whenStaticAtRest_returnsZeroCovariance() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        // specific force at rest has magnitude g, in any orientation
        val g = estimator.gravity
        val direction = doubleArrayOf(1.0, 2.0, -2.0) // norm 3
        setBodyAcceleration(
            estimator,
            direction[0] / 3.0 * g,
            direction[1] / 3.0 * g,
            direction[2] / 3.0 * g
        )

        estimator.estimate()

        assertScaledIdentity(estimator.qab, 0.0)
    }

    @Test
    fun estimate_whenDynamicAcceleration_inflatesCovarianceToScaledIdentity() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        setBodyAcceleration(estimator, 0.0, 0.0, estimator.gravity + 5.0)

        estimator.estimate()

        assertScaledIdentity(estimator.qab, estimator.s)
    }

    @Test
    fun estimate_whenFreeFall_inflatesCovariance() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        setBodyAcceleration(estimator, 0.0, 0.0, 0.0)

        estimator.estimate()

        assertScaledIdentity(estimator.qab, estimator.s)
    }

    @Test
    fun estimate_whenNearEpsilonThreshold_switchesAtThreshold() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        estimator.s = 3.0
        val g = estimator.gravity
        val eps = estimator.epsilon

        setBodyAcceleration(estimator, g + 0.99 * eps, 0.0, 0.0)
        estimator.estimate()
        assertScaledIdentity(estimator.qab, 0.0)

        setBodyAcceleration(estimator, g + 1.01 * eps, 0.0, 0.0)
        estimator.estimate()
        assertScaledIdentity(estimator.qab, 3.0)

        // back to static: covariance returns to the minimum
        setBodyAcceleration(estimator, 0.0, -g, 0.0)
        estimator.estimate()
        assertScaledIdentity(estimator.qab, 0.0)
    }

    @Test
    fun estimate_outputIsSymmetricPositiveSemidefinite() {
        val randomizer = UniformRandomizer()
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator()
        repeat(50) {
            setBodyAcceleration(
                estimator,
                randomizer.nextDouble(-20.0, 20.0),
                randomizer.nextDouble(-20.0, 20.0),
                randomizer.nextDouble(-20.0, 20.0)
            )
            estimator.estimate()

            Assert.assertTrue(Utils.isSymmetric(estimator.qab, SYMMETRY_THRESHOLD))
            repeat(10) {
                val x = Matrix(3, 1)
                x.setElementAtIndex(0, randomizer.nextDouble(-1.0, 1.0))
                x.setElementAtIndex(1, randomizer.nextDouble(-1.0, 1.0))
                x.setElementAtIndex(2, randomizer.nextDouble(-1.0, 1.0))
                val q = x.transposeAndReturnNew().multiplyAndReturnNew(estimator.qab)
                    .multiplyAndReturnNew(x).getElementAtIndex(0)
                Assert.assertTrue(q >= -1e-12)
            }
        }
    }

    @Test
    fun estimate_updatesPartialResidualCovariance() {
        val estimator = SabatiniExternalAccelerationCovarianceMatrixEstimator(0.2)
        setBodyAcceleration(estimator, 0.0, 0.0, estimator.gravity)

        estimator.estimate()

        val partial = estimator.partialAccelerometerResidualCovarianceMatrix
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                Assert.assertEquals(
                    if (i == j) 0.04 else 0.0,
                    partial.getElementAt(i, j),
                    1e-12
                )
            }
        }
    }

    private fun setBodyAcceleration(
        estimator: SabatiniExternalAccelerationCovarianceMatrixEstimator,
        x: Double,
        y: Double,
        z: Double
    ) {
        val m = Matrix(3, 1)
        m.setElementAtIndex(0, x)
        m.setElementAtIndex(1, y)
        m.setElementAtIndex(2, z)
        estimator.bodyAccelerationMatrix = m
        // sanity of the helper itself
        Assert.assertEquals(sqrt(x * x + y * y + z * z), Utils.normF(m), 1e-12)
    }

    private fun assertScaledIdentity(matrix: Matrix, scale: Double) {
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                Assert.assertEquals(
                    if (i == j) scale else 0.0,
                    matrix.getElementAt(i, j),
                    1e-12
                )
            }
        }
    }

    private companion object {
        const val SYMMETRY_THRESHOLD = 1e-12
    }
}
