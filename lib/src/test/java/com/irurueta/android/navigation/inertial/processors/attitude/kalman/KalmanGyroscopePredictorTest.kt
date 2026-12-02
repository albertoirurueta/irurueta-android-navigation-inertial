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
import com.irurueta.android.navigation.inertial.processors.attitude.PhiMatrixMethod
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType
import org.junit.Assert
import org.junit.Assert.assertEquals
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class KalmanGyroscopePredictorTest {

    @Test
    fun constructor_whenDefault_hasExpectedValues() {
        val predictor = KalmanGyroscopePredictor()

        Assert.assertEquals(
            KalmanGyroscopePredictor.DEFAULT_GYROSCOPE_NOISE_PSD,
            predictor.gyroscopeNoisePsd,
            0.0
        )
        Assert.assertEquals(0.0, predictor.timeIntervalSeconds, 0.0)
    }

    @Test
    fun predict_whenStationary_biasCovariancesGrowByTheirOwnPsdTimesDt() {
        val gyroscopeBiasPsd = 3e-8
        val accelerometerBiasPsd = 7e-6
        val predictor = KalmanGyroscopePredictor(
            gyroscopeBiasNoisePsd = gyroscopeBiasPsd,
            accelerometerBiasNoisePsd = accelerometerBiasPsd
        )
        assertEquals(gyroscopeBiasPsd, predictor.gyroscopeBiasNoisePsd, 0.0)
        assertEquals(accelerometerBiasPsd, predictor.accelerometerBiasNoisePsd, 0.0)
        assertEquals(gyroscopeBiasPsd, predictor.qbg.getElementAt(0, 0), 0.0)
        assertEquals(accelerometerBiasPsd, predictor.qba.getElementAt(0, 0), 0.0)

        val dt = 0.01
        predictor.kalmanErrorCovPrePredicted = Matrix(9, 9)
        predictor.timeIntervalSeconds = dt
        predictor.predict()

        val p = predictor.kalmanErrorCovPostPredicted
        for (i in 3 until 6) {
            assertEquals(gyroscopeBiasPsd * dt, p.getElementAt(i, i), 1e-3 * gyroscopeBiasPsd * dt)
        }
        for (i in 6 until 9) {
            assertEquals(
                accelerometerBiasPsd * dt, p.getElementAt(i, i), 1e-3 * accelerometerBiasPsd * dt
            )
        }

        // reset keeps the configured values
        predictor.reset()
        assertEquals(gyroscopeBiasPsd, predictor.qbg.getElementAt(1, 1), 0.0)
        assertEquals(accelerometerBiasPsd, predictor.qba.getElementAt(2, 2), 0.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun constructor_whenNegativeGyroscopeBiasNoisePsd_throwsIllegalArgumentException() {
        KalmanGyroscopePredictor(gyroscopeBiasNoisePsd = -1.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun constructor_whenNegativeAccelerometerBiasNoisePsd_throwsIllegalArgumentException() {
        KalmanGyroscopePredictor(accelerometerBiasNoisePsd = -1.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun timeIntervalSeconds_whenNegative_throwsIllegalArgumentException() {
        KalmanGyroscopePredictor().timeIntervalSeconds = -1.0
    }

    @Test
    fun predict_whenConstantRateRotation_matchesClosedFormQuaternion() {
        for (type in QuaternionStepIntegratorType.values()) {
            val predictor = createPredictor(quaternionType = type)
            val wx = 0.3
            val wy = -0.5
            val wz = 0.7
            val norm = sqrt(wx * wx + wy * wy + wz * wz)
            predictor.nedBodyAngularSpeedTriad.setValueCoordinates(wx, wy, wz)

            // warm-up step with a tiny interval so the previous measurement equals the current one
            predictor.timeIntervalSeconds = 1e-3
            predictor.predict()
            predictor.previousBodyQ = predictor.predictedBodyQ
            val start = Quaternion(predictor.previousBodyQ)

            val dt = 0.005
            predictor.timeIntervalSeconds = dt
            val steps = 400
            for (i in 0 until steps) {
                predictor.predict()
                predictor.previousBodyQ = predictor.predictedBodyQ
                predictor.kalmanStatePrePredicted = predictor.kalmanStatePostPredicted
                predictor.kalmanErrorCovPrePredicted = predictor.kalmanErrorCovPostPredicted
            }

            // body-frame rotation multiplies on the right: q = q0 (x) dq
            val half = norm * dt * steps / 2.0
            val dq = Quaternion(cos(half), sin(half) * wx / norm, sin(half) * wy / norm,
                sin(half) * wz / norm)
            val expected = Quaternion()
            Quaternion.product(start, dq, expected)
            expected.normalize()

            val actual = Quaternion(predictor.predictedBodyQ)
            actual.normalize()
            // q and -q are the same rotation
            val dot = abs(
                expected.a * actual.a + expected.b * actual.b + expected.c * actual.c +
                        expected.d * actual.d
            )
            Assert.assertEquals("type $type", 1.0, dot, 1e-5)
        }
    }

    @Test
    fun predict_whenStationary_orientationErrorCovarianceGrowsByQuarterPsdTimesDt() {
        val psd = 1e-4
        val dt = 0.01
        val predictor = createPredictor(psd = psd)
        // no bias random walk, so only gyroscope white noise feeds the orientation error
        predictor.timeIntervalSeconds = dt

        var previous = 0.0
        for (step in 1..5) {
            predictor.qbg.initialize(0.0)
            predictor.predict()
            predictor.kalmanErrorCovPrePredicted = predictor.kalmanErrorCovPostPredicted
            val current = predictor.kalmanErrorCovPostPredicted.getElementAt(0, 0)
            Assert.assertEquals(0.25 * psd * dt, current - previous, 1e-9)
            previous = current
            for (i in 1..2) {
                Assert.assertEquals(
                    current,
                    predictor.kalmanErrorCovPostPredicted.getElementAt(i, i),
                    1e-12
                )
            }
        }
    }

    @Test
    fun predict_whenTimeIntervalIsHalved_covarianceGrowthIsHalved() {
        val psd = 1e-4
        val growth = DoubleArray(2)
        val dts = doubleArrayOf(0.02, 0.01)
        for (k in 0..1) {
            val predictor = createPredictor(psd = psd)
            predictor.timeIntervalSeconds = dts[k]
            predictor.qbg.initialize(0.0)
            predictor.predict()
            growth[k] = predictor.kalmanErrorCovPostPredicted.getElementAt(0, 0)
        }
        Assert.assertEquals(2.0, growth[0] / growth[1], 1e-4)
    }

    @Test
    fun predict_whenZeroTimeInterval_isNoOpAndFinite() {
        assertNoOp(0.0)
    }

    @Test
    fun predict_whenInfiniteTimeInterval_isNoOpAndFinite() {
        // negative and NaN intervals are rejected by the setter, so the guard in predict
        // is reachable with zero and infinite intervals
        assertNoOp(Double.POSITIVE_INFINITY)
    }

    private fun assertNoOp(dt: Double) {
        val predictor = createPredictor()
        predictor.nedBodyAngularSpeedTriad.setValueCoordinates(0.1, 0.2, 0.3)
        val q = Quaternion(0.5, 0.5, 0.5, 0.5)
        predictor.previousBodyQ = q
        val state = Matrix(9, 1)
        for (i in 0 until 9) state.setElementAtIndex(i, 0.01 * (i + 1))
        predictor.kalmanStatePrePredicted = state
        val cov = Matrix.identity(9, 9)
        cov.multiplyByScalar(0.02)
        predictor.kalmanErrorCovPrePredicted = cov

        predictor.timeIntervalSeconds = dt
        predictor.predict()

        Assert.assertEquals(q.a, predictor.predictedBodyQ.a, 0.0)
        Assert.assertEquals(q.b, predictor.predictedBodyQ.b, 0.0)
        Assert.assertEquals(q.c, predictor.predictedBodyQ.c, 0.0)
        Assert.assertEquals(q.d, predictor.predictedBodyQ.d, 0.0)
        for (i in 0 until 9) {
            Assert.assertEquals(
                state.getElementAtIndex(i),
                predictor.kalmanStatePostPredicted.getElementAtIndex(i),
                0.0
            )
            for (j in 0 until 9) {
                val v = predictor.kalmanErrorCovPostPredicted.getElementAt(i, j)
                Assert.assertTrue(v.isFinite())
                Assert.assertEquals(cov.getElementAt(i, j), v, 0.0)
            }
        }
    }

    private fun createPredictor(
        psd: Double = KalmanGyroscopePredictor.DEFAULT_GYROSCOPE_NOISE_PSD,
        quaternionType: QuaternionStepIntegratorType = QuaternionStepIntegratorType.RUNGE_KUTTA
    ): KalmanGyroscopePredictor {
        val predictor = KalmanGyroscopePredictor(
            PhiMatrixMethod.PRECISE,
            ProcessNoiseCovarianceMethod.PRECISE,
            quaternionType,
            psd
        )
        predictor.reset()
        return predictor
    }
}
