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

import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.processors.attitude.PhiMatrixMethod
import org.junit.Assert
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests properties of the phi (state transition) matrix computed by [PhiMatrixEstimator],
 * comparing against closed form ground truth: Phi = exp(A * dt), whose attitude block is the
 * rotation exp(-[w]x * dt) given by Rodrigues' formula.
 */
class PhiMatrixEstimatorTest {

    @Test
    fun create_whenDefaultMethod_returnsPreciseEstimator() {
        val estimator = PhiMatrixEstimator.create()

        Assert.assertTrue(estimator is PrecisePhiMatrixEstimator)
        Assert.assertEquals(PhiMatrixEstimator.DEFAULT_METHOD, estimator.method)
        Assert.assertNull(estimator.a)
    }

    @Test
    fun create_whenPreciseMethodAndMatrix_returnsEstimatorWithMatrix() {
        val a = processEquationMatrix(WX, WY, WZ)
        val estimator = PhiMatrixEstimator.create(a, PhiMatrixMethod.PRECISE)

        Assert.assertSame(a, estimator.a)
        Assert.assertEquals(PhiMatrixMethod.PRECISE, estimator.method)
    }

    @Test
    fun estimate_whenZeroRate_returnsIdentity() {
        val estimator = PhiMatrixEstimator.create(processEquationMatrix(0.0, 0.0, 0.0))

        val result = Matrix(N, N)
        estimator.estimate(DT, result)

        // with no rotation the exponential of A*dt is exactly [[I, -dt/2 I, 0], [0, I, 0], [0, 0, I]]
        val expected = Matrix.identity(N, N)
        for (i in 0 until 3) {
            expected.setElementAt(i, i + 3, -0.5 * DT)
        }
        Assert.assertTrue(expected.equals(result, ABSOLUTE_ERROR))

        // attitude block is identity
        Assert.assertTrue(
            Matrix.identity(3, 3).equals(result.getSubmatrix(0, 0, 2, 2), ABSOLUTE_ERROR)
        )
    }

    @Test
    fun estimate_whenZeroTimeInterval_returnsIdentity() {
        val estimator = PhiMatrixEstimator.create(processEquationMatrix(WX, WY, WZ))

        val result = Matrix(N, N)
        estimator.estimate(0.0, result)

        Assert.assertTrue(Matrix.identity(N, N).equals(result, ABSOLUTE_ERROR))
    }

    @Test
    fun estimate_whenNonZeroRate_attitudeBlockIsOrthogonalRotation() {
        for (dt in doubleArrayOf(0.002, 0.02, 0.2, 1.0)) {
            val estimator = PhiMatrixEstimator.create(processEquationMatrix(WX, WY, WZ))

            val result = Matrix(N, N)
            estimator.estimate(dt, result)

            val r = result.getSubmatrix(0, 0, 2, 2)
            val rtr = r.transposeAndReturnNew().multiplyAndReturnNew(r)
            Assert.assertTrue(Matrix.identity(3, 3).equals(rtr, ORTHOGONALITY_ERROR))
            Assert.assertEquals(1.0, Utils.det(r), ORTHOGONALITY_ERROR)
        }
    }

    @Test
    fun estimate_whenNonZeroRate_attitudeBlockMatchesRodrigues() {
        val estimator = PhiMatrixEstimator.create(processEquationMatrix(WX, WY, WZ))

        val result = Matrix(N, N)
        estimator.estimate(DT, result)

        val expected = rodrigues(-WX, -WY, -WZ, DT)
        Assert.assertTrue(expected.equals(result.getSubmatrix(0, 0, 2, 2), ABSOLUTE_ERROR))

        // bias blocks are not affected by rotation
        Assert.assertTrue(
            Matrix.identity(6, 6).equals(result.getSubmatrix(3, 3, 8, 8), ABSOLUTE_ERROR)
        )
        // bias rows do not depend on attitude
        Assert.assertEquals(
            0.0,
            Utils.normF(result.getSubmatrix(3, 0, 8, 2)),
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun estimate_whenNonZeroRate_composesOverTimeIntervals() {
        // semigroup property: Phi(2 dt) = Phi(dt)^2
        val estimator = PhiMatrixEstimator.create(processEquationMatrix(WX, WY, WZ))

        val phi = Matrix(N, N)
        estimator.estimate(DT, phi)
        val phi2 = Matrix(N, N)
        estimator.estimate(2.0 * DT, phi2)

        Assert.assertTrue(phi.multiplyAndReturnNew(phi).equals(phi2, ABSOLUTE_ERROR))
    }

    private companion object {
        const val N = 9

        const val DT = 0.02

        const val WX = Math.PI / 5.0

        const val WY = Math.PI / 10.0

        const val WZ = Math.PI / 20.0

        const val ABSOLUTE_ERROR = 1e-9

        const val ORTHOGONALITY_ERROR = 1e-8

        fun processEquationMatrix(wx: Double, wy: Double, wz: Double): Matrix {
            val a = Matrix(N, N)
            a.setSubmatrix(0, 0, 2, 2, skew(-wx, -wy, -wz))
            a.setSubmatrix(0, 3, 2, 5, Matrix.identity(3, 3).also { it.multiplyByScalar(-0.5) })
            return a
        }

        /** Skew symmetric matrix [x]x of a vector. */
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

        /** Rotation exp([w]x * dt) using Rodrigues' formula. */
        fun rodrigues(wx: Double, wy: Double, wz: Double, dt: Double): Matrix {
            val norm = sqrt(wx * wx + wy * wy + wz * wz)
            val theta = norm * dt
            val k = skew(wx / norm, wy / norm, wz / norm)
            val k2 = k.multiplyAndReturnNew(k)
            val result = Matrix.identity(3, 3)
            result.add(k.multiplyByScalarAndReturnNew(sin(theta)))
            result.add(k2.multiplyByScalarAndReturnNew(1.0 - cos(theta)))
            return result
        }
    }
}
