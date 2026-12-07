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
import com.irurueta.android.testutils.callPrivateFuncWithResult
import com.irurueta.android.testutils.getPrivateStaticProperty
import com.irurueta.statistics.UniformRandomizer
import org.junit.Assert
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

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
    fun constants_matchSuhEquation36() {
        val companion = SuhExternalAccelerationCovarianceMatrixEstimator.Companion
        val m1: Int? = companion.getPrivateStaticProperty("SUH_M1")
        val m2: Int? = companion.getPrivateStaticProperty("SUH_M2")
        val gamma: Double? = companion.getPrivateStaticProperty("SUH_GAMMA")

        // Suh 2010, eq. 36 (as cited by Bisogni's implementation): M_1 = 3, M_2 = 2, gamma = 0.1
        Assert.assertEquals(3, m1)
        Assert.assertEquals(2, m2)
        Assert.assertEquals(0.1, requireNotNull(gamma), 0.0)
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

    @Test
    fun estimate_matchesEigenDecompositionReference() {
        val random = Random(SEED)
        val sigma = 0.015
        val estimator = SuhExternalAccelerationCovarianceMatrixEstimator(sigma)

        // non-trivial H_a and P, so that the predicted residual covariance S_a is not isotropic and
        // mu_i depends on the direction u_i
        val ha = Matrix(
            3,
            ExternalAccelerationCovarianceMatrixEstimator.KALMAN_FILTER_DYNAMIC_PARAMETERS
        )
        for (i in 0 until ha.rows) {
            for (j in 0 until ha.columns) {
                ha.setElementAt(i, j, random.nextDouble() * 2.0 - 1.0)
            }
        }
        val a = Matrix(ha.columns, ha.columns)
        for (i in 0 until a.rows) {
            for (j in 0 until a.columns) {
                a.setElementAt(i, j, (random.nextDouble() * 2.0 - 1.0) * 0.01)
            }
        }
        // P = A * A' + 1e-5 * I (symmetric positive definite)
        val p = a.multiplyAndReturnNew(a.transposeAndReturnNew())
        for (i in 0 until p.rows) {
            p.setElementAt(i, i, p.getElementAt(i, i) + 1e-5)
        }
        estimator.ha = ha
        estimator.kalmanErrorCovPostPredicted = p
        val s = referencePartialResidualCovariance(ha, p, sigma)

        val reference = SuhReference(s)
        val residuals = Matrix(3, M1)
        val modes = mutableListOf<Boolean>()
        val burstStart = QUIET_SAMPLES
        val burstEnd = burstStart + BURST_SAMPLES
        val total = burstEnd + QUIET_SAMPLES
        for (k in 0 until total) {
            // the owner (KalmanAccelerometerCorrector) shifts the residuals and writes the new
            // one in the first column
            ExternalAccelerationCovarianceMatrixEstimator.circularShiftByOneColumn(residuals)
            val inBurst = k in burstStart until burstEnd
            for (i in 0 until 3) {
                val noise = (random.nextDouble() * 2.0 - 1.0) * sigma
                val value = if (inBurst) BURST_RESIDUAL[i] * (1.0 + 0.3 * random.nextDouble()) +
                    noise else noise
                residuals.setElementAt(i, 0, value)
            }
            estimator.accelerometerResiduals = residuals

            estimator.estimate()
            val expectedQab = reference.estimate(residuals)

            val scale = max(1.0, expectedQab.maxOf { row -> row.maxOf { abs(it) } })
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    Assert.assertEquals(
                        "step $k, qab($i, $j)",
                        expectedQab[i][j],
                        estimator.qab.getElementAt(i, j),
                        TOLERANCE * scale
                    )
                }
            }
            val mode: Any? = estimator.callPrivateFuncWithResult("computeAccelerationMode")
            val external = mode.toString() == "EXTERNAL_ACCELERATION_MODE"
            Assert.assertEquals("step $k, mode", reference.external, external)
            modes.add(external)
        }

        // quiet residuals at noise level never trigger the detection
        for (k in 0 until burstStart) {
            Assert.assertFalse(modes[k])
        }
        // the burst is detected from its first sample
        for (k in burstStart until burstEnd) {
            Assert.assertTrue(modes[k])
        }
        // the residual window still holds burst samples for M_1 - 1 samples after the burst; once
        // it only holds quiet samples, the lambda/mu history keeps the mode external for M_2 more
        // samples, and then it returns to no external acceleration
        val windowClear = burstEnd + M1 - 1
        for (k in burstEnd until windowClear + M2) {
            Assert.assertTrue("step $k", modes[k])
        }
        for (k in windowClear + M2 until total) {
            Assert.assertFalse("step $k", modes[k])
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

    /** Computes S_a = H_a * P * H_a' + sigma^2 * I with plain loops. */
    private fun referencePartialResidualCovariance(
        ha: Matrix,
        p: Matrix,
        sigma: Double
    ): Array<DoubleArray> {
        val n = ha.columns
        val result = Array(3) { DoubleArray(3) }
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                var sum = 0.0
                for (r in 0 until n) {
                    for (c in 0 until n) {
                        sum += ha.getElementAt(i, r) * p.getElementAt(r, c) * ha.getElementAt(j, c)
                    }
                }
                result[i][j] = sum + if (i == j) sigma * sigma else 0.0
            }
        }
        return result
    }

    /**
     * Test-side reference of Suh's estimator (eqs. 30, post-32, pre-34, 34 and 35, following
     * Bisogni's estimateExtAccCov_Suh.m and computeAccMode.m): U = ra * ra' / M_1 is decomposed
     * with eigen-decomposition (Jacobi), instead of the SVD used by the library.
     *
     * @property s predicted residual covariance S_a = H_a * P * H_a' + R_a.
     */
    private class SuhReference(private val s: Array<DoubleArray>) {
        /** Last M_2 + 1 eigenvalues, most recent first. */
        private val lambda = Array(M2 + 1) { DoubleArray(3) }

        /** Last M_2 + 1 predicted variances, most recent first. */
        private val mu = Array(M2 + 1) { DoubleArray(3) }

        /** Whether the last estimation detected external acceleration. */
        var external = false
            private set

        /** Estimates Qab from the window of residuals (3 x M_1, most recent first). */
        fun estimate(residuals: Matrix): Array<DoubleArray> {
            // eq. 30: U = 1 / M_1 * sum ra * ra'
            val u = Array(3) { DoubleArray(3) }
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    var sum = 0.0
                    for (k in 0 until M1) {
                        sum += residuals.getElementAt(i, k) * residuals.getElementAt(j, k)
                    }
                    u[i][j] = sum / M1
                }
            }

            // age the history by one sample
            for (k in M2 downTo 1) {
                lambda[k - 1].copyInto(lambda[k])
                mu[k - 1].copyInto(mu[k])
            }

            // eigen-decomposition U = sum lambda_i * u_i * u_i'
            val (values, vectors) = jacobiEigen(u)
            for (i in 0 until 3) {
                lambda[0][i] = values[i]
                // post-32: mu_i = u_i' * S_a * u_i
                var sum = 0.0
                for (r in 0 until 3) {
                    for (c in 0 until 3) {
                        sum += vectors[r][i] * s[r][c] * vectors[c][i]
                    }
                }
                mu[0][i] = sum
            }

            // pre-34: external acceleration if max_i (lambda_i - mu_i) >= gamma for any of the
            // last M_2 + 1 samples
            external = (0..M2).any { k ->
                (0 until 3).any { i -> lambda[k][i] - mu[k][i] >= GAMMA }
            }

            // eq. 35: Qab = sum max(lambda_i - mu_i, 0) * u_i * u_i' (eq. 34: zero otherwise)
            val qab = Array(3) { DoubleArray(3) }
            if (external) {
                for (i in 0 until 3) {
                    val scale = max(lambda[0][i] - mu[0][i], 0.0)
                    for (r in 0 until 3) {
                        for (c in 0 until 3) {
                            qab[r][c] += scale * vectors[r][i] * vectors[c][i]
                        }
                    }
                }
            }
            return qab
        }

        /**
         * Cyclic Jacobi eigen-decomposition of a symmetric 3x3 matrix. Returns the eigenvalues
         * and the eigenvectors as columns.
         */
        private fun jacobiEigen(m: Array<DoubleArray>): Pair<DoubleArray, Array<DoubleArray>> {
            val a = Array(3) { m[it].copyOf() }
            val v = Array(3) { i -> DoubleArray(3) { j -> if (i == j) 1.0 else 0.0 } }
            val scale = abs(a[0][0]) + abs(a[1][1]) + abs(a[2][2])
            for (sweep in 0 until MAX_JACOBI_SWEEPS) {
                val off = abs(a[0][1]) + abs(a[0][2]) + abs(a[1][2])
                if (off <= JACOBI_RELATIVE_TOLERANCE * scale) break
                for (p in 0 until 2) {
                    for (q in p + 1 until 3) {
                        if (a[p][q] == 0.0) continue
                        val theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
                        val t = (if (theta >= 0.0) 1.0 else -1.0) /
                            (abs(theta) + sqrt(theta * theta + 1.0))
                        val c = 1.0 / sqrt(t * t + 1.0)
                        val sn = t * c
                        // A = J' * A * J
                        for (k in 0 until 3) {
                            val akp = a[k][p]
                            val akq = a[k][q]
                            a[k][p] = c * akp - sn * akq
                            a[k][q] = sn * akp + c * akq
                        }
                        for (k in 0 until 3) {
                            val apk = a[p][k]
                            val aqk = a[q][k]
                            a[p][k] = c * apk - sn * aqk
                            a[q][k] = sn * apk + c * aqk
                        }
                        // V = V * J
                        for (k in 0 until 3) {
                            val vkp = v[k][p]
                            val vkq = v[k][q]
                            v[k][p] = c * vkp - sn * vkq
                            v[k][q] = sn * vkp + c * vkq
                        }
                    }
                }
            }
            return Pair(DoubleArray(3) { a[it][it] }, v)
        }
    }

    private companion object {
        const val M1 = 3
        const val M2 = 2
        const val GAMMA = 0.1
        const val SEED = 132L
        const val QUIET_SAMPLES = 6
        const val BURST_SAMPLES = 4
        const val MAX_JACOBI_SWEEPS = 50
        const val JACOBI_RELATIVE_TOLERANCE = 1e-18

        /**
         * Tolerance on qab, relative to max(1, largest |qab| entry). An absolute 1e-12 cannot be
         * met for a numerical reason: qab entries reach about 15 (m/s^2)^2 during the burst, and
         * the dominant singular vector of the library SVD and the dominant Jacobi eigenvector
         * differ by about 5e-14 (a few hundred ulps, with U condition number about 3e4), which
         * gives differences of about 3e-12 in qab (2e-13 relative) while eigenvalues agree to
         * 5e-15. An algorithmic difference (pairing, ordering, sign) would give O(1) errors.
         */
        const val TOLERANCE = 1e-12

        /** Mean burst residual, m/s^2; components are scaled independently per sample. */
        val BURST_RESIDUAL = doubleArrayOf(3.0, -1.5, 0.8)
    }
}
