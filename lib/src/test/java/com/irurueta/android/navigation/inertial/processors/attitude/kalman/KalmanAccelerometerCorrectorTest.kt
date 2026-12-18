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
import com.irurueta.android.navigation.inertial.processors.attitude.ExternalAccelerationCovarianceMatrixEstimationMethod
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.random.Random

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
    fun correct_whenInconsistentSampleAfterGap_gapDoesNotGiveItMoreWeight() {
        val noGap = correctionAngleWithExternalAcceleration(0.0, 2.0)
        val reference = correctionAngleWithExternalAcceleration(
            KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS, 2.0
        )
        val afterGap = correctionAngleWithExternalAcceleration(0.9, 2.0)

        assertTrue(noGap > 0.0)
        assertEquals(noGap, reference, 1e-12)
        // the factor 0.02 / 0.9 must not cancel the inflation of the gate
        assertEquals(noGap, afterGap, 1e-12)
    }

    @Test
    fun correct_whenConsistentSampleBelowReferenceRate_keepsReducedCovariance() {
        val atReference = correctionAngle(KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS)
        val at20Hz = correctionAngle(0.05)
        val at1Hz = correctionAngle(1.0)

        // a smaller covariance gives a larger correction
        assertTrue(at20Hz > atReference)
        assertTrue(at1Hz > at20Hz)
    }

    @Test
    fun correct_whenRateAbove50Hz_scalingIsUnchanged() {
        val atReference = correctionAngle(KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS)
        assertEquals(atReference / 4.0, correctionAngle(0.005), 0.05 * atReference / 4.0)
        assertEquals(atReference / 10.0, correctionAngle(0.002), 0.05 * atReference / 10.0)
        assertEquals(atReference, correctionAngle(0.0), 1e-12)
    }

    @Test
    fun correct_whenNoiseIsMeasuredAndResidualIsWithinTheNoiseOfTheRate_isNotInflated() {
        for (dt in doubleArrayOf(0.02, 0.005, 0.002)) {
            // deviation of one sample at this rate when that of one sample at 50 Hz is 0.015 m/s²
            val sigma = 0.015 * sqrt(0.02 / dt)
            val small = correctionAngleWithExternalAcceleration(dt, 0.2 * sigma, 0.0, true)
            val twoSigma = correctionAngleWithExternalAcceleration(dt, 2.0 * sigma, 0.0, true)
            val tenSigma = correctionAngleWithExternalAcceleration(dt, 10.0 * sigma, 0.0, true)

            // without inflation the correction is proportional to the residual
            assertEquals(10.0 * small, twoSigma, 1e-3 * twoSigma)
            // an inconsistent residual is still inflated, by its distance relative to the noise of
            // one sample at 50 Hz, so that a disturbance does not pull more at higher rates
            val distance = 100.0 * 0.02 / dt
            assertEquals(50.0 * small * 11.34 / distance, tenSigma, 1e-2 * tenSigma)
        }
    }

    @Test
    fun correct_whenNoiseIsNotMeasured_gateUsesTheNoiseOfOneSampleAt50Hz() {
        assertFalse(KalmanAccelerometerCorrector().isAccelerometerNoiseMeasured)

        // 2 deviations of one sample at 500 Hz, which are 6.3 of one sample at 50 Hz
        val extra = 2.0 * 0.015 * sqrt(10.0)
        val tuned = correctionAngleWithExternalAcceleration(0.002, extra, 0.0)
        val measured = correctionAngleWithExternalAcceleration(0.002, extra, 0.0, true)

        assertEquals(measured * 11.34 / 40.0, tuned, 1e-2 * tuned)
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

    /**
     * Pins the sign convention against Suh (2010), eqs. 19a-19e, as implemented by Bisogni's
     * `kalmanCorrect_acc.m`: Suh models the accelerometer as `y = C g~ + b_a + n_a + a_b` with
     * `g~ = [0, 0, +g]`, while the library uses specific force with the NED reference
     * `[0, 0, -g]`. Feeding Suh the negated measurement negates `z_a` and the attitude block of
     * `H_a`, so in Suh's state the accelerometer bias is the bias of the negated measurement:
     * the attitude correction and its covariance are identical and the accelerometer bias
     * changes sign.
     */
    @Test
    fun correct_whenSuhPositiveGravityModel_givesSameAttitudeCorrection() {
        val random = Random(SEED)
        val sigma = 0.015
        val g = KalmanAccelerometerCorrector.EARTH_GRAVITY

        // random predicted attitude and a true attitude a few degrees away from it
        val predicted = randomQuaternion(random, Math.PI)
        val truth = Quaternion()
        Quaternion.product(predicted, randomQuaternion(random, Math.toRadians(3.0)), truth)
        truth.normalize()

        // random predicted state [q_e; b_g; b_a] and symmetric positive definite covariance
        val statePrev = Matrix(STATE_SIZE, 1)
        for (i in 0 until STATE_SIZE) {
            statePrev.setElementAtIndex(i, random.nextDouble(-1e-3, 1e-3))
        }
        val a = Matrix(STATE_SIZE, STATE_SIZE)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                a.setElementAt(i, j, random.nextDouble(-1.0, 1.0))
            }
        }
        val covPrev = a.multiplyAndReturnNew(a.transposeAndReturnNew())
        covPrev.multiplyByScalar(1e-3)
        covPrev.add(Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-4))

        // accelerometer reading (specific force) generated by the true attitude plus a bias
        val nedToBody = truth.inverseAndReturnNew().asInhomogeneousMatrix()
        val specificForceNed = Matrix(3, 1)
        specificForceNed.setElementAtIndex(2, -g)
        val y = nedToBody.multiplyAndReturnNew(specificForceNed)
        for (i in 0 until 3) {
            y.setElementAtIndex(i, y.getElementAtIndex(i) + random.nextDouble(-0.05, 0.05))
        }

        // library: external acceleration ignored, heading restriction off, unknown time interval
        // (no rate factor)
        val corrector = KalmanAccelerometerCorrector(
            ExternalAccelerationCovarianceMatrixEstimationMethod.ZEROES
        )
        corrector.accelerometerNoiseStandardDeviation = sigma
        corrector.restrictHeadingCorrection = false
        corrector.timeIntervalSeconds = 0.0
        corrector.predictedBodyQ = predicted
        corrector.nedBodyAccelerationTriad = AccelerationTriad(
            y.getElementAtIndex(0), y.getElementAtIndex(1), y.getElementAtIndex(2)
        )
        corrector.kalmanErrorCovPostPredicted = covPrev
        corrector.kalmanStatePostPredicted = statePrev
        corrector.reset()

        // Suh's state is D x and its covariance D P D, with D = diag(I, I, -I)
        val d = Matrix.identity(STATE_SIZE, STATE_SIZE)
        for (i in 6 until STATE_SIZE) {
            d.setElementAt(i, i, -1.0)
        }
        val suhStatePrev = d.multiplyAndReturnNew(statePrev)
        val suhCovPrev = d.multiplyAndReturnNew(covPrev).multiplyAndReturnNew(d)
        val negatedY = y.multiplyByScalarAndReturnNew(-1.0)
        val (suhState, suhCov, suhMahalanobis) =
            suhAccelerometerUpdate(predicted, negatedY, g, suhStatePrev, suhCovPrev, sigma)
        // the innovation gate of the library must not fire, so that the update is plain Suh
        assertTrue("Mahalanobis distance $suhMahalanobis", suhMahalanobis < 11.34)

        corrector.correct()

        // attitude error q_e recovered from the corrected attitude: q = q_pred * [1; q_e] / norm
        val normalizedPredicted = Quaternion(predicted)
        normalizedPredicted.normalize()
        val delta = Quaternion()
        Quaternion.product(normalizedPredicted.inverseAndReturnNew(), corrector.bodyQ, delta)
        assertEquals(suhState.getElementAtIndex(0), delta.b / delta.a, TOLERANCE)
        assertEquals(suhState.getElementAtIndex(1), delta.c / delta.a, TOLERANCE)
        assertEquals(suhState.getElementAtIndex(2), delta.d / delta.a, TOLERANCE)
        // the correction is not trivially zero
        assertTrue(abs(suhState.getElementAtIndex(0)) + abs(suhState.getElementAtIndex(1)) +
                abs(suhState.getElementAtIndex(2)) > 1e-4)

        // the 3x3 attitude covariance block is identical
        val cov = corrector.kalmanErrorCovAccelerometerCorrected
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(suhCov.getElementAt(i, j), cov.getElementAt(i, j), TOLERANCE)
            }
        }

        // the gyroscope bias is identical and the accelerometer bias has the opposite sign
        val state = corrector.kalmanStateAccelerometerCorrected
        for (i in 3 until 6) {
            assertEquals(suhState.getElementAtIndex(i), state.getElementAtIndex(i), TOLERANCE)
        }
        for (i in 6 until STATE_SIZE) {
            assertEquals(-suhState.getElementAtIndex(i), state.getElementAtIndex(i), TOLERANCE)
            assertEquals(-suhState.getElementAtIndex(i), corrector.ba.getElementAtIndex(i - 6), TOLERANCE)
        }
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

    /** Correction of a consistent sample (0.02 degrees of roll error, tiny prior). */
    private fun correctionAngle(dt: Double): Double =
        correctionAngleWithExternalAcceleration(dt, 0.0, 0.02)

    /**
     * Runs one correction of a level device whose predicted attitude has a roll error.
     *
     * @param dt time interval since the previous sample, in seconds (0 disables the rate scaling).
     * @param extra external acceleration added to the x axis of the specific force, in m/s².
     * @param rollErrorDegrees roll error of the predicted attitude, in degrees.
     * @param noiseIsMeasured value of [KalmanAccelerometerCorrector.isAccelerometerNoiseMeasured].
     * @return angle between the predicted and the corrected attitudes, in radians.
     */
    private fun correctionAngleWithExternalAcceleration(
        dt: Double,
        extra: Double,
        rollErrorDegrees: Double = 1.0,
        noiseIsMeasured: Boolean = false
    ): Double {
        val truth = Quaternion(1.0, 0.0, 0.0, 0.0)
        val predicted = rollQuaternion(Math.toRadians(rollErrorDegrees))
        val corrector = createCorrector()
        corrector.isAccelerometerNoiseMeasured = noiseIsMeasured
        feed(corrector, predicted, truth)
        val triad = corrector.nedBodyAccelerationTriad
        corrector.nedBodyAccelerationTriad =
            AccelerationTriad(triad.valueX + extra, triad.valueY, triad.valueZ)
        // small prior so that the gain is proportional to 1 / R
        val p = Matrix.identity(9, 9)
        p.multiplyByScalar(1e-9)
        corrector.kalmanErrorCovPostPredicted = p
        corrector.timeIntervalSeconds = dt
        corrector.correct()
        // distance between quaternions, accurate for tiny corrections (unlike acos)
        val q = corrector.bodyQ
        return 2.0 * sqrt(
            (q.a - predicted.a).pow(2) + (q.b - predicted.b).pow(2) +
                (q.c - predicted.c).pow(2) + (q.d - predicted.d).pow(2)
        )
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

    /**
     * Suh (2010) accelerometer measurement update, eqs. 19a-19e, with gravity `g~ = [0, 0, +g]`:
     * `H_a = [2 [C g~ x], 0, I]`, `z_a = y_a - C g~`, `S_a = H_a P H_a' + R_a` (no external
     * acceleration), `K_a = P H_a' S_a^-1`, `x = x + K_a (z_a - H_a x)` and the Joseph form
     * `P = (I - K_a H_a) P (I - K_a H_a)' + K_a R_a K_a'`.
     *
     * @return updated state, updated covariance and Mahalanobis distance of the residual.
     */
    private fun suhAccelerometerUpdate(
        predictedBodyQ: Quaternion,
        measurement: Matrix,
        gravity: Double,
        statePrev: Matrix,
        covPrev: Matrix,
        sigma: Double
    ): Triple<Matrix, Matrix, Double> {
        val q = Quaternion(predictedBodyQ)
        q.normalize()
        // C: NED to body
        val c = q.inverseAndReturnNew().asInhomogeneousMatrix()
        val gTilde = Matrix(3, 1)
        gTilde.setElementAtIndex(2, gravity)
        val cg = c.multiplyAndReturnNew(gTilde)

        // eq. 19d: H_a
        val skew = Utils.skewMatrix(cg)
        skew.multiplyByScalar(2.0)
        val h = Matrix(3, STATE_SIZE)
        h.setSubmatrix(0, 0, 2, 2, skew)
        h.setSubmatrix(0, 6, 2, 8, Matrix.identity(3, 3))
        val ht = h.transposeAndReturnNew()

        // eq. 19e: z_a
        val z = measurement.subtractAndReturnNew(cg)

        // eq. 19a: S_a and K_a (gain)
        val r = Matrix.identity(3, 3).multiplyByScalarAndReturnNew(sigma * sigma)
        val s = h.multiplyAndReturnNew(covPrev).multiplyAndReturnNew(ht)
        s.add(r)
        val invS = Utils.inverse(s)
        val k = covPrev.multiplyAndReturnNew(ht).multiplyAndReturnNew(invS)

        // eq. 19b: residual and state
        val residual = z.subtractAndReturnNew(h.multiplyAndReturnNew(statePrev))
        val state = statePrev.addAndReturnNew(k.multiplyAndReturnNew(residual))
        val mahalanobis = residual.transposeAndReturnNew().multiplyAndReturnNew(invS)
            .multiplyAndReturnNew(residual).getElementAtIndex(0)

        // eq. 19c: Joseph covariance
        val temp = Matrix.identity(STATE_SIZE, STATE_SIZE)
        temp.subtract(k.multiplyAndReturnNew(h))
        val cov = temp.multiplyAndReturnNew(covPrev).multiplyAndReturnNew(temp.transposeAndReturnNew())
        cov.add(k.multiplyAndReturnNew(r).multiplyAndReturnNew(k.transposeAndReturnNew()))

        return Triple(state, cov, mahalanobis)
    }

    /**
     * Random unit quaternion with a rotation angle up to [maxAngle] about a random axis.
     */
    private fun randomQuaternion(random: Random, maxAngle: Double): Quaternion {
        val x = random.nextDouble(-1.0, 1.0)
        val y = random.nextDouble(-1.0, 1.0)
        val z = random.nextDouble(-1.0, 1.0)
        val norm = kotlin.math.sqrt(x * x + y * y + z * z)
        val angle = random.nextDouble(-maxAngle, maxAngle)
        val s = sin(angle / 2.0) / norm
        return Quaternion(cos(angle / 2.0), x * s, y * s, z * s)
    }

    private fun rollQuaternion(angle: Double) =
        Quaternion(cos(angle / 2.0), sin(angle / 2.0), 0.0, 0.0)

    private fun dot(a: Quaternion, b: Quaternion) = a.a * b.a + a.b * b.b + a.c * b.c + a.d * b.d

    private companion object {
        const val SEED = 32L
        const val STATE_SIZE = 9
        const val TOLERANCE = 1e-12
    }
}
