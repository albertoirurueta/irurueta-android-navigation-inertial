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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.simulation.AttitudeRunResult
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.geometry.Quaternion
import kotlin.math.cos
import kotlin.math.sin

/**
 * Helpers shared by the scenario tests.
 */
internal object ScenarioSupport {
    /**
     * Sampling rates, in Hz, every standard scenario runs at.
     */
    val RATES_HZ = intArrayOf(50, 200, 500)

    /**
     * Attitude error, in degrees, below which an estimate counts as converged in the reported
     * convergence time (the error must stay below it for one second).
     */
    const val CONVERGENCE_THRESHOLD_DEG = 1.0

    /**
     * Builds a rotation of [angle] radians about a unit [axis].
     *
     * @param axis unit rotation axis.
     * @param angle angle in radians.
     * @return rotation quaternion.
     */
    fun axisAngle(axis: DoubleArray, angle: Double): Quaternion {
        val s = sin(angle / 2.0)
        return Quaternion(cos(angle / 2.0), axis[0] * s, axis[1] * s, axis[2] * s)
    }

    /**
     * Hamilton product `a ⊗ b`.
     *
     * @param a left operand.
     * @param b right operand.
     * @return product.
     */
    fun multiply(a: Quaternion, b: Quaternion): Quaternion {
        val result = Quaternion()
        Quaternion.product(a, b, result)
        result.normalize()
        return result
    }

    /**
     * Non identity start attitude with distinct yaw (30°), pitch (20°) and roll (10°):
     * `q = Rz(30°) ⊗ Rx(20°) ⊗ Ry(10°)` (device-to-ENU).
     *
     * @return start attitude.
     */
    fun distinctStart(): Quaternion {
        val yaw = axisAngle(doubleArrayOf(0.0, 0.0, 1.0), Math.toRadians(30.0))
        val pitch = axisAngle(doubleArrayOf(1.0, 0.0, 0.0), Math.toRadians(20.0))
        val roll = axisAngle(doubleArrayOf(0.0, 1.0, 0.0), Math.toRadians(10.0))
        return multiply(multiply(yaw, pitch), roll)
    }

    /**
     * Prints one line of the per-scenario metric table (parsed by the PR report).
     *
     * @param scenario scenario name.
     * @param rateHz sampling rate.
     * @param processor processor name.
     * @param result run outcome.
     */
    fun report(scenario: String, rateHz: Int, processor: String, result: AttitudeRunResult) {
        val maxDeg = Math.toDegrees(result.max())
        val rmseDeg = Math.toDegrees(result.rmse())
        val noiseDeg = Math.toDegrees(result.restNoise())
        val convergence = result.convergenceTime(Math.toRadians(CONVERGENCE_THRESHOLD_DEG))
            ?.let { "%.3f s".format(it) } ?: "never"
        println(
            "SCENARIO|%s|%d Hz|%s|n=%d|rmse=%.4f deg|max=%.4f deg|noise=%.4f deg|conv=%s".format(
                scenario, rateHz, processor, result.size, rmseDeg, maxDeg, noiseDeg, convergence
            )
        )
    }

    /**
     * Reference gyroscope integrator used to validate the harness: starts at the truth of the
     * first sample and applies each increment as a body rotation on the right,
     * `q_k = q_(k-1) ⊗ exp(ω_k Δt)` (Groves eq. 5.7), with the exact quaternion exponential.
     *
     * Its only error is the zero-order hold of the angular rate, which shrinks with the sample
     * rate. A processor that does not converge the same way has an integration defect.
     *
     * @param incrementOnLeft when true the increment multiplies on the left (`exp(ω_k Δt) ⊗ q`),
     * which is wrong for a body-frame increment unless the rotation axis is fixed. It reproduces
     * the defect of `RelativeGyroscopeAttitudeProcessor` (issue #14, point 2).
     * @return adapter returning the integrated ENU device attitude.
     */
    fun referenceGyroscopeIntegrator(incrementOnLeft: Boolean = false): AttitudeRunnerAdapter {
        var attitude: Quaternion? = null
        var previousNs = 0L
        return AttitudeRunnerAdapter { sample ->
            val current = attitude
            val next = if (current == null) {
                Quaternion(sample.truth.attitude)
            } else {
                val dt = (sample.timestampNs - previousNs) * 1e-9
                val v = DoubleArray(3) { sample.gyroscope[it] * dt }
                val theta = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
                val dq = if (theta < 1e-12) {
                    Quaternion(1.0, v[0] / 2.0, v[1] / 2.0, v[2] / 2.0)
                } else {
                    val s = sin(theta / 2.0) / theta
                    Quaternion(cos(theta / 2.0), v[0] * s, v[1] * s, v[2] * s)
                }
                if (incrementOnLeft) multiply(dq, current) else multiply(current, dq)
            }
            attitude = next
            previousNs = sample.timestampNs
            Quaternion(next)
        }
    }
}
