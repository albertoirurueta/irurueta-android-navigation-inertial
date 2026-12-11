/*
 * Copyright (C) 2023 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.CholeskyDecomposer
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod
import org.junit.Assert
import org.junit.Test

/**
 * Tests properties shared by every [ProcessNoiseCovarianceIntegrator] implementation: the
 * integrated discrete process noise covariance Qd must be symmetric positive definite and, for
 * small time intervals, Qd ~ Q * dt (hence proportional to dt).
 */
class ProcessNoiseCovarianceIntegratorTest {

    @Test
    fun create_whenDefault_returnsPreciseIntegrator() {
        val integrator = ProcessNoiseCovarianceIntegrator.create()

        Assert.assertTrue(integrator is PreciseProcessNoiseCovarianceIntegrator)
        Assert.assertEquals(ProcessNoiseCovarianceMethod.PRECISE, integrator.method)
    }

    @Test
    fun create_whenBetter_returnsBetterIntegrator() {
        val integrator =
            ProcessNoiseCovarianceIntegrator.create(method = ProcessNoiseCovarianceMethod.BETTER)

        Assert.assertTrue(integrator is BetterProcessNoiseCovarianceIntegrator)
    }

    @Test
    fun integrate_returnsSymmetricPositiveDefiniteMatrix() {
        for (method in ProcessNoiseCovarianceMethod.values()) {
            for (dt in dtsFor(method)) {
                val result = integrate(method, dt)

                val asymmetry = Utils.normF(result.subtractAndReturnNew(result.transposeAndReturnNew()))
                Assert.assertEquals("$method dt=$dt", 0.0, asymmetry, SYMMETRY_ERROR)

                // symmetrize to discard round-off asymmetry before the strict Cholesky test
                val symmetric = result.addAndReturnNew(result.transposeAndReturnNew())
                symmetric.multiplyByScalar(0.5)
                val decomposer = CholeskyDecomposer(symmetric)
                decomposer.decompose()
                Assert.assertTrue("$method dt=$dt", decomposer.isSPD)
            }
        }
    }

    @Test
    fun integrate_whenSmallTimeInterval_isProportionalToTimeInterval() {
        for (method in ProcessNoiseCovarianceMethod.values()) {
            val dt = if (method == ProcessNoiseCovarianceMethod.BETTER) 1e-4 else DT
            val single = integrate(method, dt)
            val double = integrate(method, 2.0 * dt)

            // Qd(2 dt) = 2 Qd(dt) + O(dt^2)
            val expected = single.multiplyByScalarAndReturnNew(2.0)
            val relativeError =
                Utils.normF(double.subtractAndReturnNew(expected)) / Utils.normF(expected)
            Assert.assertTrue("$method relative error $relativeError", relativeError < 5e-2)

            // and Qd(dt) ~ Q * dt
            val qDt = q().multiplyByScalarAndReturnNew(dt)
            val relativeError2 =
                Utils.normF(single.subtractAndReturnNew(qDt)) / Utils.normF(qDt)
            Assert.assertTrue("$method relative error $relativeError2", relativeError2 < 5e-2)
        }
    }

    /**
     * The precise integrator used to rely on a Romberg integrator whose relative convergence test
     * never succeeds for entries that are numerically zero, so it threw for the time intervals of
     * a 50 - 500 Hz sensor (dt below ~0.01 s). It must return a symmetric positive definite
     * matrix.
     */
    @Test
    fun integrate_whenPreciseAndSensorRateTimeInterval_returnsSymmetricPositiveDefiniteMatrix() {
        for (dt in doubleArrayOf(0.002, 0.005)) {
            val result = integrate(ProcessNoiseCovarianceMethod.PRECISE, dt)

            val symmetric = result.addAndReturnNew(result.transposeAndReturnNew())
            symmetric.multiplyByScalar(0.5)
            val decomposer = CholeskyDecomposer(symmetric)
            decomposer.decompose()
            Assert.assertTrue("dt=$dt", decomposer.isSPD)
        }
    }

    @Test
    fun integrate_whenZeroTimeInterval_returnsZero() {
        for (method in ProcessNoiseCovarianceMethod.values()) {
            val result = integrate(method, 0.0)

            Assert.assertEquals(method.toString(), 0.0, Utils.normF(result), ZERO_ERROR)
        }
    }

    @Test
    fun integrate_whenNoRotation_matchesClosedForm() {
        // with A = 0, Qd = Q * dt exactly
        for (method in ProcessNoiseCovarianceMethod.values()) {
            val integrator = ProcessNoiseCovarianceIntegrator.create(q(), Matrix(N, N), method)
            val result = Matrix(N, N)
            integrator.integrate(DT, result)

            Assert.assertTrue(
                method.toString(),
                q().multiplyByScalarAndReturnNew(DT).equals(result, ZERO_ERROR)
            )
        }
    }

    private companion object {
        const val N = 9

        const val DT = 0.02

        /** Time intervals of 500 Hz to 10 Hz sensors. */
        @Suppress("UNUSED_PARAMETER")
        fun dtsFor(method: ProcessNoiseCovarianceMethod): DoubleArray =
            doubleArrayOf(0.001, 0.002, 0.005, 0.02, 0.1)

        const val SYMMETRY_ERROR = 1e-9

        const val ZERO_ERROR = 1e-12

        fun integrate(method: ProcessNoiseCovarianceMethod, dt: Double): Matrix {
            val integrator = ProcessNoiseCovarianceIntegrator.create(q(), a(), method)
            val result = Matrix(N, N)
            integrator.integrate(dt, result)
            return result
        }

        /** Process equation matrix: attitude error rotating at a constant rate, coupled to gyro bias. */
        fun a(): Matrix {
            val a = Matrix(N, N)
            a.setSubmatrix(0, 0, 2, 2, skew(-WX, -WY, -WZ))
            a.setSubmatrix(0, 3, 2, 5, Matrix.identity(3, 3).also { it.multiplyByScalar(-0.5) })
            return a
        }

        const val WX = Math.PI / 50.0

        const val WY = Math.PI / 100.0

        const val WZ = Math.PI / 200.0

        /** Diagonal continuous time noise covariance with strictly positive entries. */
        fun q(): Matrix {
            val q = Matrix(N, N)
            for (i in 0 until 3) {
                q.setElementAt(i, i, 0.25 * 0.006 * 0.006)
                q.setElementAt(i + 3, i + 3, 1e-6)
                q.setElementAt(i + 6, i + 6, 1e-6)
            }
            return q
        }

        fun skew(x: Double, y: Double, z: Double): Matrix {
            val m = Matrix(3, 3)
            m.setElementAt(0, 1, -z)
            m.setElementAt(0, 2, y)
            m.setElementAt(1, 0, z)
            m.setElementAt(1, 2, -x)
            m.setElementAt(2, 0, -y)
            m.setElementAt(2, 1, x)
            return m
        }
    }
}
