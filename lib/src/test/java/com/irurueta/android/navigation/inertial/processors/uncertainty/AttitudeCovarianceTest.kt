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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.Random
import kotlin.math.abs
import kotlin.math.sqrt

@RunWith(RobolectricTestRunner::class)
class AttitudeCovarianceTest {

    @Test
    fun constructor_hasExpectedDefaults() {
        val covariance = AttitudeCovariance()

        assertEquals(AttitudeErrorFrame.BODY, covariance.frame)
        assertEquals(1.0, covariance.attitude.a, 0.0)
        assertEquals(9, covariance.covariance.size)
        assertTrue(covariance.covariance.all { it == 0.0 })
    }

    @Test
    fun set_copiesAttitudeCovarianceAndFrame() {
        val attitude = Quaternion(0.5, 0.5, 0.5, 0.5)
        val source = DoubleArray(9) { it.toDouble() }
        val covariance = AttitudeCovariance()

        covariance.set(attitude, source, AttitudeErrorFrame.NED)
        attitude.a = 1.0
        attitude.b = 0.0
        source[0] = 100.0

        assertEquals(0.5, covariance.attitude.a, 0.0)
        assertEquals(0.5, covariance.attitude.b, 0.0)
        assertEquals(0.0, covariance.covariance[0], 0.0)
        assertEquals(8.0, covariance.covariance[8], 0.0)
        assertEquals(AttitudeErrorFrame.NED, covariance.frame)
        assertNotSame(attitude, covariance.attitude)
        assertSame(covariance.covariance, covariance.covariance)
    }

    @Test
    fun set_withShortCovariance_throws() {
        val covariance = AttitudeCovariance()

        assertThrows(IllegalArgumentException::class.java) {
            covariance.set(Quaternion(), DoubleArray(8), AttitudeErrorFrame.BODY)
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.setCovariance(DoubleArray(8))
        }
    }

    @Test
    fun setCovariance_withMatrixBlockAndScale_copiesScaledBlock() {
        val matrix = Matrix(9, 9)
        for (i in 0 until 9) {
            for (j in 0 until 9) {
                matrix.setElementAt(i, j, (10 * i + j).toDouble())
            }
        }
        val covariance = AttitudeCovariance()

        covariance.setCovariance(matrix, 4.0)
        assertEquals(4.0 * 22.0, covariance.covariance[2 * 3 + 2], 0.0)
        assertEquals(4.0 * 1.0, covariance.covariance[1], 0.0)

        covariance.setCovariance(matrix, 1.0, 3, 3)
        assertEquals(33.0, covariance.covariance[0], 0.0)
        assertEquals(55.0, covariance.covariance[8], 0.0)

        assertThrows(IllegalArgumentException::class.java) {
            covariance.setCovariance(matrix, 1.0, 7, 0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.setCovariance(matrix, 1.0, -1, 0)
        }
    }

    @Test
    fun copyTo_copiesEverything() {
        val covariance = randomCovariance(Random(1), Quaternion(0.0, 1.0, 0.0, 0.0))
        covariance.frame = AttitudeErrorFrame.NED
        val result = AttitudeCovariance()

        covariance.copyTo(result)

        assertEquals(AttitudeErrorFrame.NED, result.frame)
        assertEquals(covariance.attitude.b, result.attitude.b, 0.0)
        assertTrue(covariance.covariance.contentEquals(result.covariance))
    }

    @Test
    fun toFrame_sameFrame_copies() {
        val covariance = randomCovariance(Random(2), unitQuaternion(0.3, -0.2, 0.5, 0.1))
        val result = AttitudeCovariance()

        covariance.toFrame(AttitudeErrorFrame.BODY, result)

        assertTrue(covariance.covariance.contentEquals(result.covariance))
        assertEquals(AttitudeErrorFrame.BODY, result.frame)
    }

    @Test
    fun toFrame_bodyToNedWithNinetyDegreeAttitude_swapsAxes() {
        // 90 degrees about z: body x -> NED y, body y -> NED -x, body z -> NED z
        val s = sqrt(0.5)
        val covariance = AttitudeCovariance()
        covariance.set(
            Quaternion(s, 0.0, 0.0, s),
            doubleArrayOf(1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0),
            AttitudeErrorFrame.BODY
        )
        val result = AttitudeCovariance()

        covariance.toFrame(AttitudeErrorFrame.NED, result)

        assertEquals(AttitudeErrorFrame.NED, result.frame)
        assertEquals(2.0, result.covariance[0], 1e-12)
        assertEquals(1.0, result.covariance[4], 1e-12)
        assertEquals(3.0, result.covariance[8], 1e-12)
        assertEquals(0.0, result.covariance[1], 1e-12)
        assertEquals(s, result.attitude.a, 0.0)
    }

    @Test
    fun toFrame_roundTrip_returnsOriginalAndAllowsAliasing() {
        val random = Random(3)
        val covariance = randomCovariance(random, unitQuaternion(0.3, -0.2, 0.5, 0.1))
        val original = covariance.covariance.copyOf()

        covariance.toFrame(AttitudeErrorFrame.NED, covariance)
        assertEquals(AttitudeErrorFrame.NED, covariance.frame)
        // trace is invariant under rotation
        assertEquals(original[0] + original[4] + original[8],
            covariance.covariance[0] + covariance.covariance[4] + covariance.covariance[8], 1e-12)

        covariance.toFrame(AttitudeErrorFrame.BODY, covariance)
        for (i in 0 until 9) {
            assertEquals(original[i], covariance.covariance[i], 1e-12)
        }
    }

    @Test
    fun getQuaternionCovariance_matchesKalmanProcessor() {
        val processor = convergedProcessor()
        val covariance = fromProcessor(processor)
        val result = Matrix(4, 4)

        covariance.getQuaternionCovariance(result)

        val expected = processor.nedAttitudeCovariance!!
        for (i in 0 until 4) {
            for (j in 0 until 4) {
                assertEquals(expected.getElementAt(i, j), result.getElementAt(i, j), 1e-15)
            }
        }
    }

    @Test
    fun getEulerAnglesCovariance_matchesKalmanProcessor() {
        val processor = convergedProcessor()
        val covariance = fromProcessor(processor)
        val result = Matrix(3, 3)

        covariance.getEulerAnglesCovariance(result)

        val expected = processor.eulerAnglesCovariance!!
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val e = expected.getElementAt(i, j)
                assertEquals(e, result.getElementAt(i, j), 1e-9 * abs(e) + 1e-18)
            }
        }
    }

    @Test
    fun getQuaternionCovariance_nedFrame_isSymmetricWithNonNegativeDiagonal() {
        val covariance = randomCovariance(Random(4), unitQuaternion(0.3, -0.2, 0.5, 0.1))
        covariance.frame = AttitudeErrorFrame.NED
        val result = Matrix(4, 4)

        covariance.getQuaternionCovariance(result)

        assertSymmetricNonNegative(result)
    }

    @Test
    fun getQuaternionCovariance_nedFrame_matchesBodyFrameAfterConversion() {
        // the quaternion covariance cannot depend on the frame used to express the same error
        val body = randomCovariance(Random(5), unitQuaternion(0.3, -0.2, 0.5, 0.1))
        val ned = AttitudeCovariance()
        body.toFrame(AttitudeErrorFrame.NED, ned)
        val expected = Matrix(4, 4)
        val result = Matrix(4, 4)

        body.getQuaternionCovariance(expected)
        ned.getQuaternionCovariance(result)

        for (i in 0 until 4) {
            for (j in 0 until 4) {
                assertEquals(expected.getElementAt(i, j), result.getElementAt(i, j), 1e-12)
            }
        }
    }

    @Test
    fun getEulerAnglesCovariance_matchesFiniteDifferences() {
        val covariance = randomCovariance(Random(6), unitQuaternion(0.9, 0.2, -0.3, 0.1))
        val result = Matrix(3, 3)
        covariance.getEulerAnglesCovariance(result)

        val expected = finiteDifferenceCovariance(covariance) { q, angles -> q.toEulerAngles(angles) }

        assertMatricesClose(expected, result, 1e-5)
        assertSymmetricNonNegative(result)
    }

    @Test
    fun getQuaternionAndEulerAnglesCovariance_matchesSeparateGetters() {
        for (frame in AttitudeErrorFrame.values()) {
            val covariance = randomCovariance(Random(8), unitQuaternion(0.9, 0.2, -0.3, 0.1))
            covariance.frame = frame
            val quaternion = Matrix(4, 4)
            val euler = Matrix(3, 3)
            covariance.getQuaternionAndEulerAnglesCovariance(quaternion, euler)

            val expectedQuaternion = Matrix(4, 4)
            val expectedEuler = Matrix(3, 3)
            covariance.getQuaternionCovariance(expectedQuaternion)
            covariance.getEulerAnglesCovariance(expectedEuler)

            assertMatricesClose(expectedQuaternion, quaternion, 0.0)
            assertMatricesClose(expectedEuler, euler, 0.0)
        }
    }

    @Test
    fun getQuaternionAndEulerAnglesCovariance_withWrongSize_throws() {
        val covariance = AttitudeCovariance()
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getQuaternionAndEulerAnglesCovariance(Matrix(3, 3), Matrix(3, 3))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getQuaternionAndEulerAnglesCovariance(Matrix(4, 4), Matrix(4, 4))
        }
    }

    @Test
    fun getRotationVectorCovariance_matchesFiniteDifferences() {
        val covariance = randomCovariance(Random(7), unitQuaternion(0.9, 0.2, -0.3, 0.1))
        val result = Matrix(3, 3)
        covariance.getRotationVectorCovariance(result)

        val expected =
            finiteDifferenceCovariance(covariance) { q, v -> q.toRotationVector(v) }

        assertMatricesClose(expected, result, 1e-5)
        assertSymmetricNonNegative(result)
    }

    @Test
    fun getEulerAndRotationVectorCovariance_withWrongSize_throw() {
        val covariance = AttitudeCovariance()

        assertThrows(IllegalArgumentException::class.java) {
            covariance.getQuaternionCovariance(Matrix(3, 3))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getEulerAnglesCovariance(Matrix(4, 4))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getRotationVectorCovariance(Matrix(3, 4))
        }
    }

    @Test
    fun getStandardDeviationsAndMargins_returnScaledSquareRootOfDiagonal() {
        val covariance = AttitudeCovariance()
        covariance.set(
            unitQuaternion(1.0, 0.0, 0.0, 0.0),
            doubleArrayOf(4.0, 0.0, 0.0, 0.0, 9.0, 0.0, 0.0, 0.0, -1e-30),
            AttitudeErrorFrame.BODY
        )
        val sigmas = DoubleArray(3)
        val euler = DoubleArray(3)
        val vector = DoubleArray(3)

        covariance.getStandardDeviations(sigmas)
        covariance.getEulerAnglesMargins(2.0, euler)
        covariance.getRotationVectorMargins(2.0, vector)

        assertEquals(2.0, sigmas[0], 1e-12)
        assertEquals(3.0, sigmas[1], 1e-12)
        assertEquals(0.0, sigmas[2], 0.0)
        // identity attitude: Euler angles and rotation vector equal the small angle
        assertEquals(4.0, euler[0], 1e-9)
        assertEquals(6.0, euler[1], 1e-9)
        assertEquals(4.0, vector[0], 1e-9)
        assertEquals(6.0, vector[1], 1e-9)
        assertEquals(0.0, vector[2], 1e-9)
    }

    @Test
    fun resultArrays_withWrongSize_throw() {
        val covariance = AttitudeCovariance()

        assertThrows(IllegalArgumentException::class.java) {
            covariance.getStandardDeviations(DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getEulerAnglesMargins(1.0, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getRotationVectorMargins(1.0, DoubleArray(2))
        }
    }

    private fun convergedProcessor(): KalmanAbsoluteAttitudeProcessor {
        val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticAt(ScenarioSupport.distinctStart(), 5.0),
            100,
            ImuErrorModel.TYPICAL_PHONE
        )
        for (sample in samples) {
            processor.process(sample.toSyncedAccelerometerGyroscope())
        }
        return processor
    }

    private fun fromProcessor(processor: KalmanAbsoluteAttitudeProcessor): AttitudeCovariance {
        val covariance = AttitudeCovariance()
        covariance.setAttitude(processor.bodyAttitude)
        // q_e is half the angle: Σ_angle = 4 Σ_qe
        covariance.setCovariance(processor.kalmanErrorCovariance, 4.0)
        covariance.frame = AttitudeErrorFrame.BODY
        return covariance
    }

    private fun randomCovariance(random: Random, attitude: Quaternion): AttitudeCovariance {
        val a = DoubleArray(9) { 1e-3 * random.nextGaussian() }
        val sigma = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                for (k in 0 until 3) {
                    sigma[i * 3 + j] += a[i * 3 + k] * a[j * 3 + k]
                }
            }
        }
        val result = AttitudeCovariance()
        result.set(attitude, sigma, AttitudeErrorFrame.BODY)
        return result
    }

    private fun unitQuaternion(a: Double, b: Double, c: Double, d: Double): Quaternion {
        val q = Quaternion(a, b, c, d)
        q.normalize()
        return q
    }

    /**
     * Covariance of f(q ⊗ [1; δ/2]) estimated by central finite differences of the map from the
     * small body rotation to f, propagated as J Σ Jᵀ.
     */
    private fun finiteDifferenceCovariance(
        covariance: AttitudeCovariance,
        f: (Quaternion, DoubleArray) -> Unit
    ): Matrix {
        val h = 1e-6
        val jacobian = Array(3) { DoubleArray(3) }
        for (k in 0 until 3) {
            val plus = DoubleArray(3)
            val minus = DoubleArray(3)
            evaluate(covariance.attitude, k, h, f, plus)
            evaluate(covariance.attitude, k, -h, f, minus)
            for (i in 0 until 3) {
                jacobian[i][k] = (plus[i] - minus[i]) / (2.0 * h)
            }
        }
        val result = Matrix(3, 3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                var sum = 0.0
                for (k in 0 until 3) {
                    for (l in 0 until 3) {
                        sum += jacobian[i][k] * covariance.covariance[k * 3 + l] * jacobian[j][l]
                    }
                }
                result.setElementAt(i, j, sum)
            }
        }
        return result
    }

    private fun evaluate(
        attitude: Quaternion,
        axis: Int,
        delta: Double,
        f: (Quaternion, DoubleArray) -> Unit,
        result: DoubleArray
    ) {
        val angle = DoubleArray(3)
        angle[axis] = delta
        val half = delta / 2.0
        val error = Quaternion(1.0, 0.0, 0.0, 0.0)
        when (axis) {
            0 -> error.b = half
            1 -> error.c = half
            else -> error.d = half
        }
        error.normalize()
        val q = Quaternion()
        Quaternion.product(attitude, error, q)
        q.normalize()
        f(q, result)
    }

    private fun assertMatricesClose(expected: Matrix, actual: Matrix, relTol: Double) {
        assertEquals(expected.rows, actual.rows)
        assertEquals(expected.columns, actual.columns)
        var scale = 0.0
        for (i in 0 until expected.rows) {
            scale = maxOf(scale, abs(expected.getElementAt(i, i)))
        }
        for (i in 0 until expected.rows) {
            for (j in 0 until expected.columns) {
                assertEquals(
                    expected.getElementAt(i, j), actual.getElementAt(i, j), relTol * scale
                )
            }
        }
    }

    private fun assertSymmetricNonNegative(matrix: Matrix) {
        for (i in 0 until matrix.rows) {
            assertTrue(matrix.getElementAt(i, i) >= 0.0)
            for (j in 0 until matrix.columns) {
                assertEquals(matrix.getElementAt(i, j), matrix.getElementAt(j, i), 1e-18)
            }
        }
    }
}
