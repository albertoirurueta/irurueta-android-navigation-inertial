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
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

class KalmanMagnetometerCorrectorTest {

    @Test
    fun defaults_areExpected() {
        val corrector = KalmanMagnetometerCorrector()

        assertTrue(corrector.yawOnlyGain)
        assertTrue(corrector.isLastUpdateAccepted)
        assertEquals(
            KalmanMagnetometerCorrector.DEFAULT_MAX_RELATIVE_NORM_DEVIATION,
            corrector.maxRelativeNormDeviation,
            0.0
        )
    }

    @Test
    fun maxRelativeNormDeviation_whenNegative_throws() {
        val corrector = KalmanMagnetometerCorrector()
        assertThrows(IllegalArgumentException::class.java) {
            corrector.maxRelativeNormDeviation = -1.0
        }
    }

    @Test
    fun correct_atTrueAttitude_residualIsZeroAndStateUnchanged() {
        val corrector = buildCorrector(TRUE_YAW, TRUE_YAW)

        corrector.correct()

        assertTrue(corrector.isLastUpdateAccepted)
        for (i in 0 until STATE_SIZE) {
            assertEquals(0.0, corrector.kalmanStateMagnetometerCorrected.getElementAtIndex(i), 1e-9)
        }
    }

    @Test
    fun correct_whenYawErrorOf10Degrees_correctsTowardsTrueHeading() {
        val errorRad = Math.toRadians(10.0)
        val estimatedYaw = TRUE_YAW + errorRad
        val corrector = buildCorrector(estimatedYaw, TRUE_YAW)

        corrector.correct()

        assertTrue(corrector.isLastUpdateAccepted)
        val corrected = applyCorrection(estimatedYaw, corrector.kalmanStateMagnetometerCorrected)
        val newError = abs(wrap(yawOf(corrected) - TRUE_YAW))
        assertTrue("error $newError not reduced", newError < errorRad * 0.5)
    }

    @Test
    fun correct_whenYawOnlyGain_roll_and_pitchAreNotCorrected() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val corrector = buildCorrector(estimatedYaw, TRUE_YAW)
        corrector.yawOnlyGain = true

        corrector.correct()

        // body vertical axis for a level attitude is body z: x and y corrections are zero
        val state = corrector.kalmanStateMagnetometerCorrected
        assertEquals(0.0, state.getElementAtIndex(0), 1e-9)
        assertEquals(0.0, state.getElementAtIndex(1), 1e-9)
        assertTrue(abs(state.getElementAtIndex(2)) > 1e-3)
    }

    @Test
    fun correct_whenFullGain_reducesYawErrorButLeaksIntoRollAndPitch() {
        val errorRad = Math.toRadians(10.0)
        val estimatedYaw = TRUE_YAW + errorRad
        val corrector = buildCorrector(estimatedYaw, TRUE_YAW)
        corrector.yawOnlyGain = false

        corrector.correct()

        val state = corrector.kalmanStateMagnetometerCorrected
        for (i in 0 until STATE_SIZE) {
            assertTrue("i=$i v=${state.getElementAtIndex(i)}", state.getElementAtIndex(i).isFinite())
        }
        val corrected = applyCorrection(estimatedYaw, state)
        assertTrue(abs(wrap(yawOf(corrected) - TRUE_YAW)) < errorRad)
        // without the yaw restriction the correction also leaks into roll/pitch (body x and y)
        assertTrue(abs(state.getElementAtIndex(0)) + abs(state.getElementAtIndex(1)) > 1e-4)
    }

    @Test
    fun correct_whenMeasurementInMicroteslas_isRejectedByGate() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val corrector = buildCorrector(estimatedYaw, TRUE_YAW, measurementScale = 1e6)

        corrector.correct()

        assertFalse(corrector.isLastUpdateAccepted)
        for (i in 0 until STATE_SIZE) {
            assertEquals(
                corrector.kalmanStateAccelerometerCorrected.getElementAtIndex(i),
                corrector.kalmanStateMagnetometerCorrected.getElementAtIndex(i),
                0.0
            )
        }
        assertEquals(
            corrector.kalmanErrorCovAccelerometerCorrected,
            corrector.kalmanErrorCovMagnetometerCorrected
        )
    }

    @Test
    fun correct_whenReferenceIsZero_isRejected() {
        val corrector = buildCorrector(TRUE_YAW, TRUE_YAW)
        corrector.magneticFluxDensity = MagneticFluxDensityTriad()

        corrector.correct()

        assertFalse(corrector.isLastUpdateAccepted)
    }

    @Test
    fun correct_whenResidualIsConsistentWithCovariance_noiseIsNotInflated() {
        val corrector = buildCorrector(TRUE_YAW - Math.toRadians(10.0), TRUE_YAW)
        corrector.correct()

        assertTrue(corrector.isLastUpdateAccepted)
        assertEquals(1.0, corrector.noiseScale, 0.0)
    }

    @Test
    fun correct_whenFieldIsRotatedHorizontallyAndAttitudeIsWellKnown_gainIsReduced() {
        // a disturbance that keeps the norm and the dip of the field, but rotates it 30 degrees
        // about the vertical: it passes the norm and dip gates
        val rotation = Math.toRadians(30.0)
        val smallVariance = 1e-6

        val corrector = buildCorrector(TRUE_YAW, TRUE_YAW + rotation)
        corrector.kalmanErrorCovAccelerometerCorrected =
            Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(smallVariance)
        corrector.correct()

        assertTrue(corrector.isLastUpdateAccepted)
        // the residual (about 10 microteslas, 20 standard deviations) is far beyond what the
        // covariances explain
        assertTrue(corrector.noiseScale > 10.0)

        // gain of a plain Kalman update for the same covariances: with the vertical error
        // variance p and the horizontal field h, the yaw error correction would be
        // p * 2h / (p * 4h^2 + r) times the residual, which is the reference to improve on
        val r = corrector.magnetometerNoiseStandardDeviation.let { it * it }
        val plainGain = smallVariance * 2.0 * NORTH / (smallVariance * 4.0 * NORTH * NORTH + r)
        val plainStep = plainGain * NORTH * kotlin.math.sin(rotation)
        val step = kotlin.math.abs(corrector.kalmanStateMagnetometerCorrected.getElementAtIndex(2))
        assertTrue(step < 0.1 * plainStep)
        assertTrue(corrector.kalmanStateMagnetometerCorrected.getBuffer().all { it.isFinite() })
    }

    // Since #15 the yaw restriction is applied to the observation model (H_m * r_3 r_3') and not
    // to the gain as in Suh's eqs. 21b/22a; this is a deliberate difference (#32), pinned here
    // against a reference of the restricted model.
    @Test
    fun correct_whenYawOnly_matchesRestrictedObservationModel() {
        assertMatchesReference(
            yawOnlyGain = true,
            MagnetometerUpdateReference.Form.RESTRICTED_OBSERVATION
        )
    }

    @Test
    fun correct_whenYawOnly_differsFromSuhGainProjection() {
        // high magnetic dip (70 degrees), tilted attitude and a pure heading error of 2 degrees
        val dip = Math.toRadians(HIGH_DIP_DEGREES)
        val mn = Matrix.newFromArray(
            doubleArrayOf(FIELD_NORM * cos(dip), 0.0, FIELD_NORM * sin(dip))
        )
        val estimated = Quaternion(Math.toRadians(10.0), Math.toRadians(-5.0), 0.0)
        val truth = Quaternion()
        Quaternion.product(yawQuaternion(Math.toRadians(2.0)), estimated, truth)
        truth.normalize()
        val cTrue = Matrix(3, 3)
        truth.inverseAndReturnNew().toMatrixRotation(cTrue)
        val y = cTrue.multiplyAndReturnNew(mn)
        val p = Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-2)
        val x = Matrix(STATE_SIZE, 1)

        val corrector = KalmanMagnetometerCorrector()
        corrector.correctedBodyQ = Quaternion(estimated)
        corrector.magneticFluxDensity =
            MagneticFluxDensityTriad(mn.buffer[0], mn.buffer[1], mn.buffer[2])
        corrector.nedBodyMagneticFluxDensityTriad =
            MagneticFluxDensityTriad(y.buffer[0], y.buffer[1], y.buffer[2])
        corrector.kalmanErrorCovAccelerometerCorrected = p
        corrector.kalmanStateAccelerometerCorrected = x
        corrector.correct()
        assertTrue(corrector.isLastUpdateAccepted)

        val suh = MagnetometerUpdateReference.update(
            MagnetometerUpdateReference.Form.SUH_GAIN_PROJECTION,
            estimated,
            mn,
            y,
            x,
            p,
            corrector.magnetometerNoiseStandardDeviation
        )

        // the states differ by much more than the numerical tolerance
        val libraryState = corrector.kalmanStateMagnetometerCorrected
        var maxDifference = 0.0
        for (i in 0 until STATE_SIZE) {
            maxDifference = max(
                maxDifference,
                abs(libraryState.getElementAtIndex(i) - suh.state.getElementAtIndex(i))
            )
        }
        assertTrue("max state difference $maxDifference", maxDifference > 1e-6)

        // yaw correction: component of the attitude error along r_3 = C_n_b [0, 0, 1]'
        val c = Matrix(3, 3)
        estimated.inverseAndReturnNew().toMatrixRotation(c)
        val r3 = c.multiplyAndReturnNew(Matrix.newFromArray(doubleArrayOf(0.0, 0.0, 1.0)))
        val libraryYaw = yawComponent(r3, libraryState)
        val suhYaw = yawComponent(r3, suh.state)
        println("KALMAN_MAG_YAW|library=$libraryYaw|suh=$suhYaw")
        assertTrue("library $libraryYaw and Suh $suhYaw have different signs", libraryYaw * suhYaw > 0.0)
        assertTrue("library $libraryYaw smaller than Suh $suhYaw", abs(libraryYaw) >= abs(suhYaw))
    }

    @Test
    fun correct_whenFullGain_matchesSuhEquations21WithoutYawRestriction() {
        assertMatchesReference(yawOnlyGain = false, MagnetometerUpdateReference.Form.FULL)
    }

    @Test
    fun timeIntervalSeconds_isZeroByDefault() {
        assertEquals(0.0, KalmanMagnetometerCorrector().timeIntervalSeconds, 0.0)
    }

    @Test
    fun correct_whenTimeIntervalIs500Hz_matchesUnscaledCorrectorWithSigmaTimesSqrt10() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val scaled = buildCorrector(estimatedYaw, TRUE_YAW)
        scaled.timeIntervalSeconds = 0.002
        scaled.correct()

        val reference = buildCorrector(estimatedYaw, TRUE_YAW)
        reference.magnetometerNoiseStandardDeviation =
            reference.magnetometerNoiseStandardDeviation * sqrt(10.0)
        reference.correct()

        assertEquals(1.0, reference.noiseScale, 0.0)
        assertEquals(10.0, scaled.noiseScale, 1e-12)
        assertMatrixEquals(
            "state",
            reference.kalmanStateMagnetometerCorrected,
            scaled.kalmanStateMagnetometerCorrected
        )
        assertMatrixEquals(
            "covariance",
            reference.kalmanErrorCovMagnetometerCorrected,
            scaled.kalmanErrorCovMagnetometerCorrected
        )
    }

    @Test
    fun correct_whenTimeIntervalIs50Hz_matchesUnscaledCorrector() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val scaled = buildCorrector(estimatedYaw, TRUE_YAW)
        scaled.timeIntervalSeconds = KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS
        scaled.correct()

        val reference = buildCorrector(estimatedYaw, TRUE_YAW)
        reference.correct()

        assertEquals(1.0, scaled.noiseScale, 1e-12)
        assertMatrixEquals(
            "state",
            reference.kalmanStateMagnetometerCorrected,
            scaled.kalmanStateMagnetometerCorrected
        )
        assertMatrixEquals(
            "covariance",
            reference.kalmanErrorCovMagnetometerCorrected,
            scaled.kalmanErrorCovMagnetometerCorrected
        )
    }

    @Test
    fun correct_whenTimeIntervalIsLongerThanReference_scalesCovarianceBelowOne() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val slow = buildCorrector(estimatedYaw, TRUE_YAW)
        slow.timeIntervalSeconds = 0.04
        slow.correct()

        // a covariance below the unscaled one at rates under 50 Hz
        assertEquals(0.5, slow.noiseScale, 1e-12)
        assertTrue(slow.kalmanStateMagnetometerCorrected.getElementAtIndex(2).isFinite())
    }

    @Test
    fun correct_whenTimeIntervalIsNotValid_matchesUnscaledCorrector() {
        val estimatedYaw = TRUE_YAW + Math.toRadians(10.0)
        val reference = buildCorrector(estimatedYaw, TRUE_YAW)
        reference.correct()

        for (dt in doubleArrayOf(0.0, Double.NaN, -0.01, Double.POSITIVE_INFINITY)) {
            val corrector = buildCorrector(estimatedYaw, TRUE_YAW)
            corrector.timeIntervalSeconds = dt
            corrector.correct()

            assertEquals(1.0, corrector.noiseScale, 0.0)
            assertMatrixEquals(
                "state $dt",
                reference.kalmanStateMagnetometerCorrected,
                corrector.kalmanStateMagnetometerCorrected
            )
            assertMatrixEquals(
                "covariance $dt",
                reference.kalmanErrorCovMagnetometerCorrected,
                corrector.kalmanErrorCovMagnetometerCorrected
            )
        }
    }

    @Test
    fun correct_whenTimeIntervalChanges_innovationGateDecisionIsUnaffected() {
        val rotation = Math.toRadians(30.0)
        val unscaled = buildCorrector(TRUE_YAW, TRUE_YAW + rotation)
        unscaled.kalmanErrorCovAccelerometerCorrected =
            Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-6)
        unscaled.correct()
        assertTrue(unscaled.noiseScale > 1.0)

        val scaled = buildCorrector(TRUE_YAW, TRUE_YAW + rotation)
        scaled.kalmanErrorCovAccelerometerCorrected =
            Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-6)
        scaled.timeIntervalSeconds = 0.002
        scaled.correct()

        // the gate tests against the unscaled covariance, the rate factor is applied on top
        assertEquals(unscaled.noiseScale * 10.0, scaled.noiseScale, 1e-9 * scaled.noiseScale)

        // a consistent residual stays consistent at any rate
        val consistent = buildCorrector(TRUE_YAW - Math.toRadians(10.0), TRUE_YAW)
        consistent.timeIntervalSeconds = 0.0004
        consistent.correct()
        assertEquals(50.0, consistent.noiseScale, 1e-9)
    }

    @Test
    fun correct_whenInconsistentAfterLongInterval_intervalDoesNotCancelTheGateInflation() {
        val rotation = Math.toRadians(30.0)
        val covariance = Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-6)
        val unscaled = buildCorrector(TRUE_YAW, TRUE_YAW + rotation)
        unscaled.kalmanErrorCovAccelerometerCorrected = covariance
        unscaled.correct()
        assertTrue(unscaled.noiseScale > 1.0)

        val afterGap = buildCorrector(TRUE_YAW, TRUE_YAW + rotation)
        afterGap.kalmanErrorCovAccelerometerCorrected = covariance
        afterGap.timeIntervalSeconds = 1.0
        afterGap.correct()

        assertEquals(unscaled.noiseScale, afterGap.noiseScale, 0.0)
        assertMatrixEquals(
            "state",
            unscaled.kalmanStateMagnetometerCorrected,
            afterGap.kalmanStateMagnetometerCorrected
        )
    }

    @Test
    fun correct_whenNoiseIsMeasuredAndResidualIsWithinTheNoiseOfTheRate_isNotInflated() {
        assertFalse(KalmanMagnetometerCorrector().isMagnetometerNoiseMeasured)

        // noise of one sample at 500 Hz when that of one sample at 50 Hz is the default one
        val sigma = KalmanMagnetometerCorrector.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION *
                sqrt(10.0)

        // by default the gate uses the noise at 50 Hz: 2 deviations at 500 Hz are 6.3 at 50 Hz
        val tuned = correctDisturbed(2.0 * sigma, noiseIsMeasured = false)
        assertEquals(10.0 * 40.0 / 11.34, tuned.noiseScale, 1e-2 * tuned.noiseScale)

        val measured = correctDisturbed(2.0 * sigma, noiseIsMeasured = true)
        assertEquals(10.0, measured.noiseScale, 1e-12)
    }

    @Test
    fun correct_whenNoiseIsMeasuredAndSampleIsInconsistent_inflationDoesNotChange() {
        val sigma = KalmanMagnetometerCorrector.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION *
                sqrt(10.0)
        val tuned = correctDisturbed(5.0 * sigma, noiseIsMeasured = false)
        val measured = correctDisturbed(5.0 * sigma, noiseIsMeasured = true)

        assertTrue(tuned.noiseScale > 100.0)
        assertEquals(tuned.noiseScale, measured.noiseScale, 0.0)
        assertMatrixEquals(
            "state",
            tuned.kalmanStateMagnetometerCorrected,
            measured.kalmanStateMagnetometerCorrected
        )
        assertMatrixEquals(
            "covariance",
            tuned.kalmanErrorCovMagnetometerCorrected,
            measured.kalmanErrorCovMagnetometerCorrected
        )
    }

    /**
     * Runs one correction at 500 Hz with the right heading, a tiny prior and a disturbance along
     * the vertical axis of the body.
     *
     * @param disturbance disturbance added to the measurement, in teslas.
     * @param noiseIsMeasured value of [KalmanMagnetometerCorrector.isMagnetometerNoiseMeasured].
     * @return the corrector after the update.
     */
    private fun correctDisturbed(
        disturbance: Double,
        noiseIsMeasured: Boolean
    ): KalmanMagnetometerCorrector {
        val corrector = buildCorrector(TRUE_YAW, TRUE_YAW)
        val triad = corrector.nedBodyMagneticFluxDensityTriad
        corrector.nedBodyMagneticFluxDensityTriad =
            MagneticFluxDensityTriad(triad.valueX, triad.valueY, triad.valueZ + disturbance)
        corrector.kalmanErrorCovAccelerometerCorrected =
            Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-9)
        corrector.timeIntervalSeconds = 0.002
        corrector.isMagnetometerNoiseMeasured = noiseIsMeasured
        corrector.correct()
        return corrector
    }

    private fun buildCorrector(
        estimatedYaw: Double,
        trueYaw: Double,
        measurementScale: Double = 1.0
    ): KalmanMagnetometerCorrector {
        val corrector = KalmanMagnetometerCorrector()
        corrector.correctedBodyQ = yawQuaternion(estimatedYaw)
        corrector.magneticFluxDensity = MagneticFluxDensityTriad(NORTH, 0.0, DOWN)

        // measured = C_nav_to_body(trueYaw) * m_n, with C = Rz(-yaw)
        val c = cos(trueYaw)
        val s = sin(trueYaw)
        corrector.nedBodyMagneticFluxDensityTriad = MagneticFluxDensityTriad(
            measurementScale * (c * NORTH),
            measurementScale * (-s * NORTH),
            measurementScale * DOWN
        )
        corrector.kalmanErrorCovAccelerometerCorrected =
            Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1.0)
        return corrector
    }

    /**
     * Builds random cases (attitude, reference field, predicted state and covariance, and a
     * measurement inside the norm gate) and compares the corrector with
     * [MagnetometerUpdateReference] in the given [form] (eqs. 21a-21d and 22a-22c of Suh 2010 as
     * cited by Bisogni's `kalmanCorrect_mag.m`, with the observation matrix of the form), with
     * the same innovation gate. The tolerance is relative: 1e-12 times max(1, largest expected
     * magnitude).
     */
    private fun assertMatchesReference(
        yawOnlyGain: Boolean,
        form: MagnetometerUpdateReference.Form
    ) {
        val random = Random(SEED)
        for (t in 0 until TIMES) {
            val q = Quaternion(
                1.0,
                uniform(random, 0.5),
                uniform(random, 0.5),
                uniform(random, 0.5)
            )
            q.normalize()
            val mn = Matrix.newFromArray(
                doubleArrayOf(
                    NORTH + uniform(random, 5e-6),
                    uniform(random, 5e-6),
                    DOWN + uniform(random, 5e-6)
                )
            )
            val b = Matrix(STATE_SIZE, STATE_SIZE)
            for (i in 0 until b.buffer.size) {
                b.buffer[i] = uniform(random, 1.0)
            }
            val p = b.multiplyAndReturnNew(b.transposeAndReturnNew())
            p.multiplyByScalar(1e-4)
            p.add(Matrix.identity(STATE_SIZE, STATE_SIZE).multiplyByScalarAndReturnNew(1e-6))
            val x = Matrix(STATE_SIZE, 1)
            for (i in 0 until STATE_SIZE) {
                x.buffer[i] = uniform(random, 1e-3)
            }

            // measurement = C m~ + H_m x + small noise, so that the residual is small
            val c = Matrix(3, 3)
            q.inverseAndReturnNew().toMatrixRotation(c)
            val cm = c.multiplyAndReturnNew(mn)
            val h = Matrix(3, STATE_SIZE)
            h.setSubmatrix(0, 0, 2, 2, Utils.skewMatrix(cm).multiplyByScalarAndReturnNew(2.0))
            val y = cm.addAndReturnNew(h.multiplyAndReturnNew(x))
            for (i in 0 until 3) {
                y.buffer[i] += uniform(random, 0.2e-6)
            }

            val corrector = KalmanMagnetometerCorrector()
            corrector.yawOnlyGain = yawOnlyGain
            corrector.correctedBodyQ = Quaternion(q)
            corrector.magneticFluxDensity =
                MagneticFluxDensityTriad(mn.buffer[0], mn.buffer[1], mn.buffer[2])
            corrector.nedBodyMagneticFluxDensityTriad =
                MagneticFluxDensityTriad(y.buffer[0], y.buffer[1], y.buffer[2])
            corrector.kalmanErrorCovAccelerometerCorrected = p
            corrector.kalmanStateAccelerometerCorrected = x

            corrector.correct()

            assertTrue(corrector.isLastUpdateAccepted)

            val expected = MagnetometerUpdateReference.update(
                form,
                q,
                mn,
                y,
                x,
                p,
                corrector.magnetometerNoiseStandardDeviation
            )

            assertEquals(
                "noise scale, case $t",
                expected.noiseScale,
                corrector.noiseScale,
                RELATIVE_TOLERANCE * expected.noiseScale
            )
            assertMatrixEquals(
                "state, case $t",
                expected.state,
                corrector.kalmanStateMagnetometerCorrected
            )
            assertMatrixEquals(
                "covariance, case $t",
                expected.covariance,
                corrector.kalmanErrorCovMagnetometerCorrected
            )
        }
    }

    /**
     * Asserts element-wise equality with a tolerance of [RELATIVE_TOLERANCE] times
     * max(1, largest |expected| entry).
     */
    private fun assertMatrixEquals(message: String, expected: Matrix, actual: Matrix) {
        assertEquals(expected.rows, actual.rows)
        assertEquals(expected.columns, actual.columns)
        val scale = max(1.0, expected.buffer.maxOf { abs(it) })
        for (i in expected.buffer.indices) {
            assertEquals(
                "$message, element $i",
                expected.buffer[i],
                actual.buffer[i],
                RELATIVE_TOLERANCE * scale
            )
        }
    }

    /**
     * Component of the attitude error (first three state elements) along [r3].
     */
    private fun yawComponent(r3: Matrix, state: Matrix): Double {
        var result = 0.0
        for (i in 0 until 3) {
            result += r3.getElementAtIndex(i) * state.getElementAtIndex(i)
        }
        return result
    }

    private fun uniform(random: Random, halfRange: Double) =
        (2.0 * random.nextDouble() - 1.0) * halfRange

    private fun yawQuaternion(yaw: Double) = Quaternion(cos(yaw / 2), 0.0, 0.0, sin(yaw / 2))

    /** Applies q_new = q (x) [1, e] like the accelerometer corrector does. */
    private fun applyCorrection(yaw: Double, state: Matrix): Quaternion {
        val error = Quaternion(
            1.0,
            state.getElementAtIndex(0),
            state.getElementAtIndex(1),
            state.getElementAtIndex(2)
        )
        val result = Quaternion()
        Quaternion.product(yawQuaternion(yaw), error, result)
        result.normalize()
        return result
    }

    private fun yawOf(q: Quaternion) = 2.0 * Math.atan2(q.d, q.a)

    private fun wrap(angle: Double): Double {
        var a = angle
        while (a > Math.PI) a -= 2 * Math.PI
        while (a < -Math.PI) a += 2 * Math.PI
        return a
    }

    private companion object {
        const val STATE_SIZE = 9
        const val TRUE_YAW = 0.6
        const val NORTH = 20e-6
        const val DOWN = 40e-6
        const val SEED = 32L
        const val TIMES = 50
        const val RELATIVE_TOLERANCE = 1e-12
        const val HIGH_DIP_DEGREES = 70.0
        const val FIELD_NORM = 50e-6
    }
}
