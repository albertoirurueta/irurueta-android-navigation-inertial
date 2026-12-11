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
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.numerical.integration.IntegrationException
import com.irurueta.statistics.UniformRandomizer
import com.irurueta.units.AngularSpeedUnit
import org.junit.Assert
import org.junit.Test
import java.lang.IllegalStateException

class BetterProcessNoiseCovarianceIntegratorTest {
    @Test
    fun constructor_whenNoParameters_returnsExpectedValues() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        Assert.assertNull(integrator.a)
        Assert.assertNull(integrator.q)
        Assert.assertEquals(ProcessNoiseCovarianceMethod.BETTER, integrator.method)
    }

    @Test
    fun constructor_whenValidParameters_returnsExpectedValues() {
        val a = Matrix(ROWS, COLUMNS)
        val q = Matrix(ROWS, COLUMNS)
        val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)

        Assert.assertSame(a, integrator.a)
        Assert.assertSame(q, integrator.q)
        Assert.assertEquals(ProcessNoiseCovarianceMethod.BETTER, integrator.method)
    }

    @Test
    fun constructor_whenInvalidQRows_throwsIllegalArgumentException() {
        val a = Matrix(ROWS, COLUMNS)
        val q = Matrix(1, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            BetterProcessNoiseCovarianceIntegrator(q, a)
        }
    }

    @Test
    fun constructor_whenInvalidQColumns_throwsIllegalArgumentException() {
        val a = Matrix(ROWS, COLUMNS)
        val q = Matrix(ROWS, 1)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            BetterProcessNoiseCovarianceIntegrator(q, a)
        }
    }

    @Test
    fun constructor_whenInvalidARows_throwsIllegalArgumentException() {
        val a = Matrix(1, COLUMNS)
        val q = Matrix(ROWS, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            BetterProcessNoiseCovarianceIntegrator(q, a)
        }
    }

    @Test
    fun constructor_whenInvalidAColumns_throwsIllegalArgumentException() {
        val a = Matrix(ROWS, 1)
        val q = Matrix(ROWS, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            BetterProcessNoiseCovarianceIntegrator(q, a)
        }
    }

    @Test
    fun a_whenInvalidRows_throwsIllegalArgumentException() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.a)

        val a = Matrix(1, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.a = a
        }
    }

    @Test
    fun a_whenInvalidColumns_throwsIllegalArgumentException() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.a)

        val a = Matrix(ROWS, 1)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.a = a
        }
    }

    @Test
    fun a_whenValid_setsExpectedValue() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.a)

        // set new value
        val a = Matrix(ROWS, COLUMNS)
        integrator.a = a

        // check
        Assert.assertSame(a, integrator.a)
    }

    @Test
    fun q_whenInvalidRows_throwsIllegalArgumentException() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.q)

        val q = Matrix(1, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.q = q
        }
    }

    @Test
    fun q_whenInvalidColumns_throwsIllegalArgumentException() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.q)

        val q = Matrix(ROWS, 1)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.q = q
        }
    }

    @Test
    fun q_whnValid_setsExpectedValue() {
        val integrator = BetterProcessNoiseCovarianceIntegrator()

        // check initial value
        Assert.assertNull(integrator.q)

        // set new value
        val q = Matrix(ROWS, COLUMNS)
        integrator.q = q

        // check
        Assert.assertSame(q, integrator.q)
    }

    @Test
    fun method_returnsExpectedValue() {
        val a = Matrix(ROWS, COLUMNS)
        val q = Matrix(ROWS, COLUMNS)
        val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)

        Assert.assertEquals(ProcessNoiseCovarianceMethod.BETTER, integrator.method)
    }

    @Test
    fun integrate_returnsExpectedResult() {
        for (t in 0 until TIMES) {
            val a = generateProcessEquationMatrix()
            val q = generateContinuousTimeProcessNoiseCovarianceMatrix()

            val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)

            val result = Matrix(ROWS, COLUMNS)
            integrator.integrate(TIME_INTERVAL, result)

            val expected = computeBetterApproximateIntegration(q, a)
            Assert.assertEquals(expected, result)

            val preciseIntegrator = PreciseProcessNoiseCovarianceIntegrator(q, a)
            val preciseResult = Matrix(ROWS, COLUMNS)
            try {
                preciseIntegrator.integrate(TIME_INTERVAL, preciseResult)
            } catch (_: IntegrationException) {
                continue
            }

            val error = Utils.normF(result.subtractAndReturnNew(preciseResult))

            val result2 = computeApproximateIntegration(q, a)
            val error2 = Utils.normF(result2.subtractAndReturnNew(preciseResult))

            Assert.assertTrue(error2 >= error)

            break
        }
    }

    /**
     * Pins the approximate discretisation (Suh 2010, eq. 16b) to the first-order expansion of the
     * exact integral of eq. post-15, `Qd = ∫₀^dt Φ(s)·Q·Φ(s)ᵀ ds` with `Φ(s) = exp(A·s)`:
     *
     * `Qd = Q·dt + ½(A·Q + Q·Aᵀ)·dt² + ⅙(A²·Q + 2·A·Q·Aᵀ + Q·(Aᵀ)²)·dt³ + O(dt⁴)`.
     *
     * The integrator must return the first two terms exactly (with the `dt²` factor that Bisogni's
     * `kalmanPredict.m` omits). Its difference to [PreciseProcessNoiseCovarianceIntegrator] is
     * then the `dt³` term: the absolute difference falls as `dt³` (8 times per halving of `dt`)
     * and matches the analytic `dt³` coefficient. Since `Qd` itself is `O(dt)`, the relative
     * difference falls as `dt²` (4 times per halving), not as `dt³`.
     */
    @Test
    fun integrate_isFirstOrderIntegralOfPost15() {
        val a = createProcessEquationMatrix(0.5, -1.0, 2.0)
        val q = generateContinuousTimeProcessNoiseCovarianceMatrix()
        val better = BetterProcessNoiseCovarianceIntegrator(q, a)
        val precise = PreciseProcessNoiseCovarianceIntegrator(q, a)

        val aTransposed = a.transposeAndReturnNew()
        val firstOrder = a.multiplyAndReturnNew(q)
        firstOrder.add(q.multiplyAndReturnNew(aTransposed))
        firstOrder.multiplyByScalar(0.5)

        // (A^2 Q + 2 A Q A' + Q A'^2) / 6
        val secondOrder = a.multiplyAndReturnNew(a).multiplyAndReturnNew(q)
        val aqat = a.multiplyAndReturnNew(q).multiplyAndReturnNew(aTransposed)
        aqat.multiplyByScalar(2.0)
        secondOrder.add(aqat)
        secondOrder.add(q.multiplyAndReturnNew(aTransposed).multiplyAndReturnNew(aTransposed))
        secondOrder.multiplyByScalar(1.0 / 6.0)

        val timeIntervals = doubleArrayOf(0.04, 0.02, 0.01, 0.005)
        val absoluteDifferences = DoubleArray(timeIntervals.size)
        val relativeDifferences = DoubleArray(timeIntervals.size)
        for ((k, dt) in timeIntervals.withIndex()) {
            val result = Matrix(ROWS, COLUMNS)
            better.integrate(dt, result)

            // Qd = Q dt + 1/2 (A Q + Q A') dt^2
            val expected = q.multiplyByScalarAndReturnNew(dt)
            expected.add(firstOrder.multiplyByScalarAndReturnNew(dt * dt))
            Assert.assertTrue(
                expected.equals(result, 1e-14 * Utils.normF(expected))
            )

            val preciseResult = Matrix(ROWS, COLUMNS)
            precise.integrate(dt, preciseResult)
            val difference = preciseResult.subtractAndReturnNew(result)
            absoluteDifferences[k] = Utils.normF(difference)
            relativeDifferences[k] = absoluteDifferences[k] / Utils.normF(preciseResult)

            // the difference is the dt^3 term of the series, up to O(dt^4)
            val thirdOrderTerm = secondOrder.multiplyByScalarAndReturnNew(dt * dt * dt)
            val residual = Utils.normF(difference.subtractAndReturnNew(thirdOrderTerm))
            Assert.assertTrue(residual < 0.1 * Utils.normF(thirdOrderTerm))
        }

        for (k in 1 until timeIntervals.size) {
            // halving dt divides the absolute difference by 2^3 and the relative one by 2^2
            val absoluteRatio = absoluteDifferences[k - 1] / absoluteDifferences[k]
            val relativeRatio = relativeDifferences[k - 1] / relativeDifferences[k]
            Assert.assertEquals(8.0, absoluteRatio, 0.5)
            Assert.assertEquals(4.0, relativeRatio, 0.25)
        }
    }

    @Test
    fun integrate_whenNoAMatrix_throwsIllegalStateException() {
        val q = generateContinuousTimeProcessNoiseCovarianceMatrix()
        val integrator = BetterProcessNoiseCovarianceIntegrator(q)

        val result = Matrix(ROWS, COLUMNS)
        Assert.assertThrows(IllegalStateException::class.java) {
            integrator.integrate(TIME_INTERVAL, result)
        }
    }

    @Test
    fun integrate_whenNoQMatrix_throwsIllegalStateException() {
        val a = generateProcessEquationMatrix()
        val integrator = BetterProcessNoiseCovarianceIntegrator(a = a)

        val result = Matrix(ROWS, COLUMNS)
        Assert.assertThrows(IllegalStateException::class.java) {
            integrator.integrate(TIME_INTERVAL, result)
        }
    }

    @Test
    fun integrate_whenInvalidResultRows_throwsIllegalArgumentException() {
        val a = generateProcessEquationMatrix()
        val q = generateContinuousTimeProcessNoiseCovarianceMatrix()

        val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)

        val result = Matrix(1, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.integrate(TIME_INTERVAL, result)
        }
    }

    @Test
    fun integrate_whenInvalidResultColumns_throwsIllegalArgumentException() {
        val a = generateProcessEquationMatrix()
        val q = generateContinuousTimeProcessNoiseCovarianceMatrix()

        val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)

        val result = Matrix(ROWS, 1)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.integrate(TIME_INTERVAL, result)
        }
    }

    @Test
    fun integrate_whenNegativeTimeInterval_throwsIllegalArgumentException() {
        val a = generateProcessEquationMatrix()
        val q = generateContinuousTimeProcessNoiseCovarianceMatrix()

        val integrator = BetterProcessNoiseCovarianceIntegrator(q, a)
        val result = Matrix(ROWS, COLUMNS)
        Assert.assertThrows(IllegalArgumentException::class.java) {
            integrator.integrate(-TIME_INTERVAL, result)
        }
    }

    private companion object {
        const val ROWS = 9

        const val COLUMNS = 9

        const val MIN_ANGULAR_SPEED = -Math.PI

        const val MAX_ANGULAR_SPEED = Math.PI

        const val TIME_INTERVAL = 0.02

        const val BG = 1e-6

        const val GYROSCOPE_STANDARD_DEVIATION = 0.006

        const val TIMES = 10

        fun generateProcessEquationMatrix(): Matrix {
            val randomizer = UniformRandomizer()
            val wx = randomizer.nextDouble(MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
            val wy = randomizer.nextDouble(MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
            val wz = randomizer.nextDouble(MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
            return createProcessEquationMatrix(wx, wy, wz)
        }

        fun createProcessEquationMatrix(wx: Double, wy: Double, wz: Double): Matrix {
            val angularSpeedTriad =
                AngularSpeedTriad(AngularSpeedUnit.RADIANS_PER_SECOND, wx, wy, wz)
            val angularSpeedMatrix = angularSpeedTriad.valuesAsMatrix
            val angularSpeedSkewMatrix = Utils.skewMatrix(angularSpeedMatrix)
            angularSpeedSkewMatrix.multiplyByScalar(-1.0)

            val a = Matrix(ROWS, COLUMNS)
            a.setSubmatrix(0, 0, 2, 2, angularSpeedSkewMatrix)

            val identity3 = Matrix.identity(3, 3)
            identity3.multiplyByScalar(-0.5)
            a.setSubmatrix(0, 3, 2, 5, identity3)

            return a
        }

        fun generateContinuousTimeProcessNoiseCovarianceMatrix(): Matrix {
            val rg: Matrix =
                Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)
            rg.multiplyByScalar(GYROSCOPE_STANDARD_DEVIATION * GYROSCOPE_STANDARD_DEVIATION)

            val qbg: Matrix =
                Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)
            qbg.multiplyByScalar(BG)

            val qba: Matrix =
                Matrix.identity(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)
            qba.multiplyByScalar(BG)

            val q = Matrix(ROWS, COLUMNS)
            q.setSubmatrix(0, 0, 2, 2, rg)
            q.multiplyByScalar(0.25)
            q.setSubmatrix(3, 3, 5, 5, qbg)
            q.setSubmatrix(6, 6, 8, 8, qba)

            return q
        }

        fun computeApproximateIntegration(q: Matrix, a: Matrix): Matrix {
            val qd = Matrix(q)
            qd.multiplyByScalar(TIME_INTERVAL)

            val aq = a.multiplyAndReturnNew(q)
            aq.multiplyByScalar(0.5)
            qd.add(aq)

            val aTransposed = a.transposeAndReturnNew()
            val qaTransposed = q.multiplyAndReturnNew(aTransposed)
            qaTransposed.multiplyByScalar(0.5)
            qd.add(qaTransposed)

            return qd
        }

        fun computeBetterApproximateIntegration(q: Matrix, a: Matrix): Matrix {
            val qd = Matrix(q)
            qd.multiplyByScalar(TIME_INTERVAL)

            val aq = a.multiplyAndReturnNew(q)
            aq.multiplyByScalar(0.5 * TIME_INTERVAL * TIME_INTERVAL)
            qd.add(aq)

            val aTransposed = a.transposeAndReturnNew()
            val qaTransposed = q.multiplyAndReturnNew(aTransposed)
            qaTransposed.multiplyByScalar(0.5 * TIME_INTERVAL * TIME_INTERVAL)
            qd.add(qaTransposed)

            return qd
        }
    }
}