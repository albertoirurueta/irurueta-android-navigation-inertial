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

/**
 * Test-only reference of the magnetometer update of the error-state Kalman attitude filter,
 * written directly from the equations with [Matrix] and independently of
 * [KalmanMagnetometerCorrector], in the three forms the tests compare (see [Form]).
 *
 * Common to all forms (Suh 2010 as cited by Bisogni's `kalmanCorrect_mag.m`):
 * - `C = C_n_b` from the body attitude (eq. 1), `r_3 = C·[0, 0, 1]'` (eq. 22a);
 * - `H_m = [2[C m̃×], 0, 0]` (eq. 22b) and `z_m = y_m - C m̃` (eq. 22c);
 * - `P_m = [P_aa 0; 0 0]`, the attitude block of the covariance (eq. 21a);
 * - `S_m = H P_m H' + R_m`, residual `z_m - H x`, state `x + K_m·residual` (eq. 21c) and the
 *   Joseph update `(I - K_m H) P (I - K_m H)' + K_m R_m K_m'` with the full covariance (eq. 21d),
 *   where `H` is the observation matrix of the form.
 *
 * Optionally the innovation gate of the library is applied: when the Mahalanobis distance
 * `r' S_m⁻¹ r` exceeds the chi-squared 99% value with 3 degrees of freedom, `R_m` is scaled by
 * the ratio, so that each form can be run with the same gating as the library.
 */
internal object MagnetometerUpdateReference {
    /**
     * Size of the filter state: attitude error, gyroscope bias and accelerometer bias.
     */
    private const val STATE_SIZE = 9

    /**
     * Chi-squared value at 99% with 3 degrees of freedom, as used by the library innovation gate.
     */
    private const val INNOVATION_GATE = 11.34

    /**
     * Computes the magnetometer update.
     *
     * @param form form of the update.
     * @param bodyQ body attitude (body to NED); it is not modified.
     * @param referenceNed reference magnetic flux density in NED, in Teslas (3x1).
     * @param measuredBody measured magnetic flux density in body (NED body axes), in Teslas (3x1).
     * @param state accelerometer corrected state (9x1).
     * @param covariance accelerometer corrected covariance (9x9).
     * @param sigma magnetometer noise standard deviation, in Teslas.
     * @param applyInnovationGate true to inflate `R_m` like the library innovation gate.
     * @return the updated state, covariance and the noise scale applied.
     */
    fun update(
        form: Form,
        bodyQ: Quaternion,
        referenceNed: Matrix,
        measuredBody: Matrix,
        state: Matrix,
        covariance: Matrix,
        sigma: Double,
        applyInnovationGate: Boolean = true
    ): Result {
        // C_n_b (navigation to body), eq. 1
        val q = Quaternion(bodyQ)
        q.normalize()
        val c = Matrix(3, 3)
        q.inverseAndReturnNew().toMatrixRotation(c)
        val cm = c.multiplyAndReturnNew(referenceNed)

        // H_m = [2 [C m~ x], 0, 0], eq. 22b
        val a = Utils.skewMatrix(cm).multiplyByScalarAndReturnNew(2.0)
        // r_3 r_3', eq. 22a
        val r3 = c.multiplyAndReturnNew(Matrix.newFromArray(doubleArrayOf(0.0, 0.0, 1.0)))
        val r3r3 = r3.multiplyAndReturnNew(r3.transposeAndReturnNew())

        val h = Matrix(3, STATE_SIZE)
        if (form == Form.RESTRICTED_OBSERVATION) {
            h.setSubmatrix(0, 0, 2, 2, a.multiplyAndReturnNew(r3r3))
        } else {
            h.setSubmatrix(0, 0, 2, 2, a)
        }
        val ht = h.transposeAndReturnNew()

        // z_m = y_m - C m~, eq. 22c
        val z = measuredBody.subtractAndReturnNew(cm)
        // residual z_m - H x
        val residual = z.subtractAndReturnNew(h.multiplyAndReturnNew(state))

        // R_m
        val r = Matrix.identity(3, 3).multiplyByScalarAndReturnNew(sigma * sigma)
        // P_m = [P_aa 0; 0 0], eq. 21a
        val pm = Matrix(STATE_SIZE, STATE_SIZE)
        pm.setSubmatrix(0, 0, 2, 2, covariance, 0, 0, 2, 2)
        // S_m = H P_m H' + R_m
        val hpht = h.multiplyAndReturnNew(pm).multiplyAndReturnNew(ht)
        var s = hpht.addAndReturnNew(r)

        var noiseScale = 1.0
        if (applyInnovationGate) {
            val mahalanobis = residual.transposeAndReturnNew()
                .multiplyAndReturnNew(Utils.inverse(s))
                .multiplyAndReturnNew(residual)
                .getElementAtIndex(0)
            if (mahalanobis.isFinite() && mahalanobis > INNOVATION_GATE) {
                noiseScale = mahalanobis / INNOVATION_GATE
            }
        }
        val scaledR = r.multiplyByScalarAndReturnNew(noiseScale)
        s = hpht.addAndReturnNew(scaledR)

        // K_m = P_m H' S_m^-1, eq. 21b
        var k = pm.multiplyAndReturnNew(ht).multiplyAndReturnNew(Utils.inverse(s))
        if (form == Form.SUH_GAIN_PROJECTION) {
            // K_m = (r_3 r_3' (+) 0) P_m H_m' S_m^-1, eqs. 21b and 22a
            val projector = Matrix(STATE_SIZE, STATE_SIZE)
            projector.setSubmatrix(0, 0, 2, 2, r3r3)
            k = projector.multiplyAndReturnNew(k)
        }

        // x+ = x + K_m (z_m - H x), eq. 21c
        val newState = state.addAndReturnNew(k.multiplyAndReturnNew(residual))
        // P+ = (I - K_m H) P (I - K_m H)' + K_m R_m K_m', eq. 21d, full covariance
        val iKh = Matrix.identity(STATE_SIZE, STATE_SIZE)
        iKh.subtract(k.multiplyAndReturnNew(h))
        val newCovariance = iKh.multiplyAndReturnNew(covariance)
            .multiplyAndReturnNew(iKh.transposeAndReturnNew())
        newCovariance.add(
            k.multiplyAndReturnNew(scaledR).multiplyAndReturnNew(k.transposeAndReturnNew())
        )
        return Result(newState, newCovariance, noiseScale)
    }

    /**
     * Form of the magnetometer update.
     */
    enum class Form {
        /**
         * Unrestricted update: `H = H_m` everywhere (Suh's eq. 21 without the yaw restriction,
         * the library with `yawOnlyGain = false`).
         */
        FULL,

        /**
         * Restricted observation model, the library form since #15: `H = [2[C m̃×]·r_3 r_3', 0, 0]`
         * in `S_m`, the gain, the residual and the Joseph update.
         */
        RESTRICTED_OBSERVATION,

        /**
         * Suh's eqs. 21b and 22a: `H = H_m` in `S_m`, the residual and the Joseph update, and the
         * gain pre-multiplied by the projector, `K_m = (r_3 r_3' ⊕ 0)·P_m·H_m'·S_m⁻¹`.
         */
        SUH_GAIN_PROJECTION
    }

    /**
     * Result of a reference update.
     *
     * @property state updated state (9x1).
     * @property covariance updated covariance (9x9).
     * @property noiseScale factor applied to `R_m` by the innovation gate (1 when not applied).
     */
    class Result(val state: Matrix, val covariance: Matrix, val noiseScale: Double)
}
