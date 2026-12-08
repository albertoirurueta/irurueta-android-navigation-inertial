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
package com.irurueta.android.navigation.inertial

import androidx.compose.runtime.Immutable
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType

/**
 * Accelerometer calibration of a [CalibrationResult], in the axes of the device, as shown by the
 * calibration result card of [CalibrationExperimentScreen].
 *
 * The library stores the calibration in the NED body axes used by its algorithms
 * (`x_ned = y_device`, `y_ned = x_device`, `z_ned = -z_device`, see the "Conventions" page), with
 * the model `measured = bias + Ma * f`, where `Ma = I + S + C` holds the scale factors `S` on its
 * diagonal and the cross-couplings `C` off it. This summary converts both to the axes printed on
 * the device, which are the ones a user can relate to: with `P` the axis permutation and sign
 * change above (`P = P^-1`), `bias_device = P * bias_ned` and `Ma_device = P * Ma_ned * P`.
 *
 * @property timestampMillis time the calibration was solved, in milliseconds since the epoch.
 * @property temperatureCelsius device (battery) temperature when it was solved, in °C, or null
 * when unknown.
 * @property sensorType accelerometer type the calibration was solved with; it only applies to
 * measurements of this type.
 * @property bias bias per device axis `[x, y, z]`, in m/s².
 * @property scaleAndCrossCoupling `Ma - I` in device axes, row-major 3x3 and dimensionless:
 * scale factor errors on the diagonal, cross-couplings off it.
 */
@Immutable
data class CalibrationResultSummary(
    val timestampMillis: Long,
    val temperatureCelsius: Double?,
    val sensorType: AccelerometerSensorType,
    val bias: List<Double>,
    val scaleAndCrossCoupling: List<Double>
) {
    companion object {
        /**
         * Device axis of each NED body axis: `x_ned` is the device y axis and `y_ned` the device x
         * axis.
         */
        private val NED_AXIS_OF_DEVICE_AXIS = intArrayOf(1, 0, 2)

        /**
         * Sign of each device axis relative to its NED body axis (`z_ned = -z_device`).
         */
        private val DEVICE_AXIS_SIGN = doubleArrayOf(1.0, 1.0, -1.0)

        /**
         * Builds the summary of the accelerometer block of a result.
         *
         * @param result calibration result.
         * @return summary in device axes, or null when the result has no accelerometer block.
         */
        fun from(result: CalibrationResult): CalibrationResultSummary? {
            val accelerometer = result.accelerometer ?: return null
            val nedBias = doubleArrayOf(accelerometer.biasX, accelerometer.biasY, accelerometer.biasZ)
            val ma = accelerometer.ma
            // "+ 0.0" turns the -0.0 of a sign change into 0.0, so it is not shown as "-0.000"
            val bias = List(3) { i -> DEVICE_AXIS_SIGN[i] * nedBias[NED_AXIS_OF_DEVICE_AXIS[i]] + 0.0 }
            val matrix = List(9) { index ->
                val row = index / 3
                val column = index % 3
                val value = DEVICE_AXIS_SIGN[row] * DEVICE_AXIS_SIGN[column] *
                        ma.getElementAt(NED_AXIS_OF_DEVICE_AXIS[row], NED_AXIS_OF_DEVICE_AXIS[column])
                (if (row == column) value - 1.0 else value) + 0.0
            }
            return CalibrationResultSummary(
                result.timestampMillis,
                result.temperatureCelsius,
                accelerometer.sensorType,
                bias,
                matrix
            )
        }
    }
}
