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

package com.irurueta.android.navigation.inertial.processors.uncertainty

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionVelocityConverter
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.estimators.RadiiOfCurvatureEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import java.util.Random
import kotlin.math.cos
import kotlin.math.sin

class CovarianceTransformsTest {

    @Test
    fun propagate_handComputedCase_returnsExpectedCovariance() {
        // J = [[1, 2, 0], [0, 1, 3]], Σ = diag(1, 2, 3)
        val jacobian = doubleArrayOf(1.0, 2.0, 0.0, 0.0, 1.0, 3.0)
        val covariance = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0)
        val scratch = DoubleArray(6)
        val result = DoubleArray(4)

        CovarianceTransforms.propagate(jacobian, 2, 3, covariance, scratch, result)

        // J Σ Jᵀ = [[1 + 8, 4], [4, 2 + 27]]
        assertEquals(9.0, result[0], 1e-12)
        assertEquals(4.0, result[1], 1e-12)
        assertEquals(4.0, result[2], 1e-12)
        assertEquals(29.0, result[3], 1e-12)
    }

    @Test
    fun propagate_fullCovariance_isSymmetricAndMatchesDirectProduct() {
        val random = Random(1)
        val jacobian = DoubleArray(9) { random.nextGaussian() }
        val a = DoubleArray(9) { random.nextGaussian() }
        // Σ = A Aᵀ
        val covariance = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                for (k in 0 until 3) {
                    covariance[i * 3 + j] += a[i * 3 + k] * a[j * 3 + k]
                }
            }
        }
        val result = DoubleArray(9)

        CovarianceTransforms.propagate(jacobian, 3, 3, covariance, DoubleArray(9), result)

        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(result[i * 3 + j], result[j * 3 + i], 0.0)
                var expected = 0.0
                for (k in 0 until 3) {
                    for (l in 0 until 3) {
                        expected += jacobian[i * 3 + k] * covariance[k * 3 + l] * jacobian[j * 3 + l]
                    }
                }
                assertEquals(expected, result[i * 3 + j], 1e-9)
            }
        }
    }

    @Test
    fun propagate_nonlinearMap_matchesSampleCovarianceForSmallUncertainty() {
        // f(x, y) = (x * y, x + y^2) around (2, 3): J = [[3, 2], [1, 6]]
        val sigma = 1e-4
        val covariance = doubleArrayOf(sigma * sigma, 0.0, 0.0, sigma * sigma)
        val jacobian = doubleArrayOf(3.0, 2.0, 1.0, 6.0)
        val result = DoubleArray(4)
        CovarianceTransforms.propagate(jacobian, 2, 2, covariance, DoubleArray(4), result)

        // finite-difference Jacobian of the nonlinear map
        val h = 1e-6
        val f = { x: Double, y: Double -> doubleArrayOf(x * y, x + y * y) }
        val dx = f(2.0 + h, 3.0).zip(f(2.0 - h, 3.0)) { p, m -> (p - m) / (2 * h) }
        val dy = f(2.0, 3.0 + h).zip(f(2.0, 3.0 - h)) { p, m -> (p - m) / (2 * h) }
        val numeric = doubleArrayOf(dx[0], dy[0], dx[1], dy[1])
        val expected = DoubleArray(4)
        CovarianceTransforms.propagate(numeric, 2, 2, covariance, DoubleArray(4), expected)

        for (i in 0 until 4) {
            assertEquals(expected[i], result[i], 1e-14)
        }
    }

    @Test
    fun propagate_invalidSizes_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.propagate(
                DoubleArray(5), 2, 3, DoubleArray(9), DoubleArray(6), DoubleArray(4)
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.propagate(
                DoubleArray(6), 2, 3, DoubleArray(8), DoubleArray(6), DoubleArray(4)
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.propagate(
                DoubleArray(6), 2, 3, DoubleArray(9), DoubleArray(5), DoubleArray(4)
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.propagate(
                DoubleArray(6), 2, 3, DoubleArray(9), DoubleArray(6), DoubleArray(3)
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.propagate(
                DoubleArray(6), 0, 3, DoubleArray(9), DoubleArray(6), DoubleArray(4)
            )
        }
    }

    @Test
    fun symmetrize_averagesOffDiagonalElements() {
        val matrix = doubleArrayOf(1.0, 2.0, 3.0, 4.0)
        CovarianceTransforms.symmetrize(matrix, 2)
        assertEquals(2.5, matrix[1], 0.0)
        assertEquals(2.5, matrix[2], 0.0)
        assertEquals(1.0, matrix[0], 0.0)
        assertEquals(4.0, matrix[3], 0.0)

        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.symmetrize(DoubleArray(3), 2)
        }
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.symmetrize(DoubleArray(3), 0)
        }
    }

    @Test
    fun nedToPoseJacobian_reproducesConvertedTranslation() {
        val random = Random(2)
        val jacobian = DoubleArray(9)
        val expected = DoubleArray(3)
        repeat(100) {
            val heading = (random.nextDouble() - 0.5) * 2.0 * Math.PI
            val c = cos(heading)
            val s = sin(heading)
            val dn = random.nextGaussian() * 10.0
            val de = random.nextGaussian() * 10.0
            val dd = random.nextGaussian() * 10.0

            CovarianceTransforms.nedToPoseJacobian(c, s, jacobian)
            ENUtoNEDConverter.convertPoint(c * dn + s * de, -s * dn + c * de, dd, expected)

            val input = doubleArrayOf(dn, de, dd)
            for (i in 0 until 3) {
                var value = 0.0
                for (j in 0 until 3) {
                    value += jacobian[i * 3 + j] * input[j]
                }
                assertEquals(expected[i], value, 1e-9)
            }
        }
    }

    @Test
    fun nedToPoseJacobian_resultTooSmall_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.nedToPoseJacobian(1.0, 0.0, DoubleArray(8))
        }
    }

    @Test
    fun nedToPoseSmallRotationJacobian_isProperRotation() {
        val random = Random(3)
        val m = DoubleArray(9)
        repeat(20) {
            val heading = (random.nextDouble() - 0.5) * 2.0 * Math.PI
            CovarianceTransforms.nedToPoseSmallRotationJacobian(cos(heading), sin(heading), m)

            val det = m[0] * (m[4] * m[8] - m[5] * m[7]) -
                    m[1] * (m[3] * m[8] - m[5] * m[6]) +
                    m[2] * (m[3] * m[7] - m[4] * m[6])
            assertEquals(1.0, det, 1e-12)

            // orthonormal: M Mᵀ = I
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    var dot = 0.0
                    for (k in 0 until 3) {
                        dot += m[i * 3 + k] * m[j * 3 + k]
                    }
                    assertEquals(if (i == j) 1.0 else 0.0, dot, 1e-12)
                }
            }
        }
    }

    @Test
    fun nedToGeodeticJacobian_matchesFiniteDifferencesOfConverters() {
        val longitude = Math.toRadians(-3.7)
        val height = 650.0
        for (latitudeDegrees in doubleArrayOf(0.0, 41.0, 80.0)) {
            val latitude = Math.toRadians(latitudeDegrees)
            val radii = RadiiOfCurvatureEstimator.estimateRadiiOfCurvatureAndReturnNew(latitude)
            val jacobian = DoubleArray(9)
            CovarianceTransforms.nedToGeodeticJacobian(
                latitude, height, radii.rn, radii.re, jacobian
            )

            val start = ECEFPosition()
            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
                latitude, longitude, height, 0.0, 0.0, 0.0, start, ECEFVelocity()
            )
            val c = CoordinateTransformation.nedToEcefMatrix(latitude, longitude)

            for (distance in doubleArrayOf(1.0, 10.0, 100.0)) {
                for (axis in 0 until 3) {
                    val d = DoubleArray(3)
                    d[axis] = distance
                    val x = start.x + c.getElementAt(0, 0) * d[0] + c.getElementAt(0, 1) * d[1] +
                            c.getElementAt(0, 2) * d[2]
                    val y = start.y + c.getElementAt(1, 0) * d[0] + c.getElementAt(1, 1) * d[1] +
                            c.getElementAt(1, 2) * d[2]
                    val z = start.z + c.getElementAt(2, 0) * d[0] + c.getElementAt(2, 1) * d[1] +
                            c.getElementAt(2, 2) * d[2]
                    val position = NEDPosition()
                    ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(
                        x, y, z, 0.0, 0.0, 0.0, position, NEDVelocity()
                    )

                    val dLat = position.latitude - latitude
                    val dLon = position.longitude - longitude
                    val dHeight = position.height - height

                    val linear = DoubleArray(3) { row -> jacobian[row * 3 + axis] * distance }
                    // second-order curvature term (about d² tan(L) / (2 R²)) of the displacement,
                    // which the first-order Jacobian does not model, plus numerical noise
                    val secondOrder = 1e-10 + 1e-13 * distance * distance
                    assertEquals(linear[0], dLat, 2e-3 * Math.abs(linear[0]) + secondOrder)
                    assertEquals(linear[1], dLon, 2e-3 * Math.abs(linear[1]) + secondOrder)
                    assertEquals(linear[2], dHeight, 2e-3 * distance + 1e-6)
                }
            }
        }
    }

    @Test
    fun nedToGeodeticJacobian_resultTooSmall_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            CovarianceTransforms.nedToGeodeticJacobian(0.0, 0.0, 6e6, 6e6, DoubleArray(8))
        }
    }
}
