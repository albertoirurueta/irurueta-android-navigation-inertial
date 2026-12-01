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
        println(
            "SCENARIO|%s|%d Hz|%s|n=%d|rmse=%.4f deg|max=%.4f deg|noise=%.4f deg".format(
                scenario, rateHz, processor, result.size, rmseDeg, maxDeg, noiseDeg
            )
        )
    }
}
