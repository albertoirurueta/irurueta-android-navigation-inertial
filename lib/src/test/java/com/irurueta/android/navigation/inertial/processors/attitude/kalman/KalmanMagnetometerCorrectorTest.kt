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
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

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
    }
}
