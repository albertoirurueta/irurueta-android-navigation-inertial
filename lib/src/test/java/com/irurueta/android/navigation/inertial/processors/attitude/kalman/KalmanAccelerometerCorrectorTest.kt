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
import com.irurueta.android.navigation.inertial.processors.attitude.ExternalAccelerationCovarianceMatrixEstimationMethod
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

class KalmanAccelerometerCorrectorTest {

    @Test
    fun correct_whenTrueAttitudeAndSpecificForceReading_residualIsZero() {
        val corrector = createCorrector()
        val q = rollQuaternion(0.4)
        feed(corrector, q, q)

        corrector.correct()

        // zero residual -> no state change, no external acceleration, attitude unchanged
        assertEquals(0.0, corrector.externalAcceleration.valueX, 1e-9)
        assertEquals(0.0, corrector.externalAcceleration.valueY, 1e-9)
        assertEquals(0.0, corrector.externalAcceleration.valueZ, 1e-9)
        assertEquals(1.0, abs(dot(q, corrector.bodyQ)), 1e-9)
        for (i in 6..8) {
            assertEquals(0.0, corrector.kalmanStateAccelerometerCorrected.getElementAtIndex(i), 1e-9)
        }
    }

    @Test
    fun correct_whenLevelAtRest_readsMinusGravityOnDownAxisWithoutResidual() {
        val corrector = createCorrector()
        val q = Quaternion()
        feed(corrector, q, q)

        corrector.correct()

        assertEquals(-KalmanAccelerometerCorrector.EARTH_GRAVITY, corrector.nedBodyAccelerationTriad.valueZ, 1e-12)
        assertEquals(1.0, abs(dot(q, corrector.bodyQ)), 1e-12)
    }

    @Test
    fun correct_whenTiltedAttitude_correctsAboutExpectedAxisTowardsTruth() {
        val corrector = createCorrector()
        val truth = rollQuaternion(0.2)
        feed(corrector, Quaternion(), truth)

        corrector.correct()

        val corrected = corrector.bodyQ
        // correction is a roll, with the same sign as the true roll
        assertTrue(corrected.b * truth.b > 0.0)
        assertEquals(0.0, corrected.c, 1e-6)
        assertEquals(0.0, corrected.d, 1e-6)
        // and it moves closer to the truth than the prediction was
        assertTrue(abs(dot(truth, corrected)) > abs(dot(truth, Quaternion())))
    }

    @Test
    fun correct_whenSmallerSigma_gainIsLargerSoCorrectionIsCloserToTruth() {
        val truth = rollQuaternion(0.2)

        val small = createCorrector(0.001)
        feed(small, Quaternion(), truth)
        small.correct()

        val large = createCorrector(1.0)
        feed(large, Quaternion(), truth)
        large.correct()

        // a more trusted measurement (smaller sigma) pulls the estimate further towards the truth
        assertTrue(abs(dot(truth, small.bodyQ)) > abs(dot(truth, large.bodyQ)))
    }

    @Test
    fun accelerometerNoiseStandardDeviation_whenNegative_throwsIllegalArgumentException() {
        val corrector = KalmanAccelerometerCorrector()
        org.junit.Assert.assertThrows(IllegalArgumentException::class.java) {
            corrector.accelerometerNoiseStandardDeviation = -1.0
        }
    }

    @Test
    fun gravityNorm_whenNegative_throwsIllegalArgumentException() {
        val corrector = KalmanAccelerometerCorrector()
        org.junit.Assert.assertThrows(IllegalArgumentException::class.java) {
            corrector.gravityNorm = -1.0
        }
    }

    @Test
    fun correct_whenSabatiniMethod_usesUserSigmaAndKeepsZeroResidualAtTruth() {
        val corrector = KalmanAccelerometerCorrector(
            ExternalAccelerationCovarianceMatrixEstimationMethod.SABATINI
        )
        corrector.accelerometerNoiseStandardDeviation = 0.05
        val q = rollQuaternion(-0.3)
        feed(corrector, q, q)

        corrector.correct()

        assertEquals(1.0, abs(dot(q, corrector.bodyQ)), 1e-9)
    }

    @Test
    fun correct_whenRestrictHeadingCorrection_doesNotRotateAboutSpecificForceDirection() {
        // the covariance keeps a large uncertainty about the heading (z axis, almost parallel to
        // the specific force) and the prediction has a small tilt error: without the restriction
        // the filter explains the residual with a rotation about z, which changes the heading
        val predicted = rollQuaternion(0.02)
        val truth = Quaternion(1.0, 0.0, 0.0, 0.0)
        truth.fromQuaternion(
            Quaternion(cos(0.0015), 0.0, sin(0.0015), 0.0).let { pitch ->
                val result = Quaternion()
                Quaternion.product(predicted, pitch, result)
                result
            }
        )
        val unrestricted = headingRotation(predicted, truth, false)
        val restricted = headingRotation(predicted, truth, true)

        assertTrue("unrestricted heading change $unrestricted", abs(unrestricted) > 1e-3)
        assertEquals(0.0, restricted, 1e-9)
    }

    /**
     * Rotation, in radians, of the correction about the predicted specific force direction.
     */
    @Test
    fun timeIntervalSeconds_whenNegative_throwsIllegalArgumentException() {
        try {
            createCorrector().timeIntervalSeconds = -0.01
            org.junit.Assert.fail("IllegalArgumentException expected")
        } catch (_: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun correct_whenSampleRateIsTenTimesTheReference_correctionPerSampleIsAboutTenTimesSmaller() {
        val truth = Quaternion(1.0, 0.0, 0.0, 0.0)
        val predicted = rollQuaternion(Math.toRadians(1.0))

        fun correctionAngle(dt: Double): Double {
            val corrector = createCorrector()
            feed(corrector, predicted, truth)
            // small prior so that the gain is proportional to 1 / R
            val p = Matrix.identity(9, 9)
            p.multiplyByScalar(1e-9)
            corrector.kalmanErrorCovPostPredicted = p
            corrector.timeIntervalSeconds = dt
            corrector.correct()
            return 2.0 * Math.acos(Math.min(1.0, Math.abs(dot(predicted, corrector.bodyQ))))
        }

        val reference = KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS
        val unknownInterval = correctionAngle(0.0)
        val atReference = correctionAngle(reference)
        val tenTimesFaster = correctionAngle(reference / 10.0)

        // an unknown interval and the reference interval use the covariance unscaled
        assertEquals(unknownInterval, atReference, 1e-12)
        assertTrue(atReference > 0.0)
        // ten samples at 500 Hz correct as much as one sample at 50 Hz
        assertEquals(atReference / 10.0, tenTimesFaster, 0.05 * atReference / 10.0)
    }

    @Test
    fun correct_whenRestrictHeadingCorrection_headingUncertaintyDoesNotInflateTiltGain() {
        // truth is level, prediction has a 1 degree roll error and a huge heading variance
        val truth = Quaternion(1.0, 0.0, 0.0, 0.0)
        val predicted = rollQuaternion(Math.toRadians(1.0))

        fun covarianceAfter(restrict: Boolean): Matrix {
            val corrector = createCorrector()
            corrector.restrictHeadingCorrection = restrict
            feed(corrector, predicted, truth)
            val p = Matrix.identity(9, 9)
            p.multiplyByScalar(1e-8)
            // heading (about the vertical, body z when nearly level) and vertical gyro bias
            p.setElementAt(2, 2, 10.0)
            p.setElementAt(5, 5, 1.0)
            corrector.kalmanErrorCovPostPredicted = p
            corrector.correct()
            return Matrix(corrector.kalmanErrorCovAccelerometerCorrected)
        }

        val restricted = covarianceAfter(true)
        // the unobservable uncertainties are not carried in relative mode...
        assertTrue(restricted.getElementAt(2, 2) < 1e-2)
        assertTrue(restricted.getElementAt(5, 5) < 1e-3)
        // ...and the result is still a symmetric covariance with a non negative diagonal
        for (i in 0 until 9) {
            assertTrue(restricted.getElementAt(i, i) >= -1e-15)
            for (j in 0 until 9) {
                assertEquals(restricted.getElementAt(i, j), restricted.getElementAt(j, i), 1e-12)
            }
        }
        // without the restriction they are kept (absolute mode, the magnetometer observes them)
        val free = covarianceAfter(false)
        assertTrue(free.getElementAt(5, 5) > 0.5)
    }

    private fun headingRotation(
        predicted: Quaternion,
        truth: Quaternion,
        restrict: Boolean
    ): Double {
        val corrector = createCorrector()
        corrector.restrictHeadingCorrection = restrict
        feed(corrector, predicted, truth)
        val p = Matrix.identity(9, 9)
        p.multiplyByScalar(1e-8)
        p.setElementAt(2, 2, 0.2)
        corrector.kalmanErrorCovPostPredicted = p

        corrector.correct()

        // body frame rotation between prediction and correction
        val delta = Quaternion()
        Quaternion.product(predicted.inverseAndReturnNew(), corrector.bodyQ, delta)
        delta.normalize()
        val sign = if (delta.a < 0.0) -2.0 else 2.0
        // unit specific force direction in body coordinates
        val down = Matrix(3, 1)
        down.setElementAtIndex(2, -1.0)
        val u = predicted.inverseAndReturnNew().asInhomogeneousMatrix().multiplyAndReturnNew(down)
        return sign * (delta.b * u.getElementAtIndex(0) + delta.c * u.getElementAtIndex(1) +
                delta.d * u.getElementAtIndex(2))
    }

    private fun createCorrector(sigma: Double = 0.015): KalmanAccelerometerCorrector {
        val corrector = KalmanAccelerometerCorrector(
            ExternalAccelerationCovarianceMatrixEstimationMethod.ZEROES
        )
        corrector.accelerometerNoiseStandardDeviation = sigma
        return corrector
    }

    /**
     * Sets predicted attitude and an accelerometer reading (specific force) generated by the true
     * body-to-NED attitude.
     */
    private fun feed(
        corrector: KalmanAccelerometerCorrector,
        predicted: Quaternion,
        truth: Quaternion
    ) {
        corrector.predictedBodyQ = predicted

        val g = KalmanAccelerometerCorrector.EARTH_GRAVITY
        val nedToBody = truth.inverseAndReturnNew().asInhomogeneousMatrix()
        val specificForceNed = Matrix(3, 1)
        specificForceNed.setElementAtIndex(2, -g)
        val f = nedToBody.multiplyAndReturnNew(specificForceNed)
        corrector.nedBodyAccelerationTriad =
            AccelerationTriad(f.getElementAtIndex(0), f.getElementAtIndex(1), f.getElementAtIndex(2))

        val p = Matrix.identity(9, 9)
        p.multiplyByScalar(1e-2)
        corrector.kalmanErrorCovPostPredicted = p
        corrector.kalmanStatePostPredicted = Matrix(9, 1)
        corrector.reset()
    }

    private fun rollQuaternion(angle: Double) =
        Quaternion(cos(angle / 2.0), sin(angle / 2.0), 0.0, 0.0)

    private fun dot(a: Quaternion, b: Quaternion) = a.a * b.a + a.b * b.b + a.c * b.c + a.d * b.d
}
