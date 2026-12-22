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
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType

/**
 * A [CalibrationResult] in the axes of the device, as shown by the calibration result card of
 * [CalibrationExperimentScreen]. Every block is optional: a result stored by a version of the app
 * that calibrated the accelerometer only has no gyroscope, magnetometer or noise profile.
 *
 * The library stores the calibration in the NED body axes used by its algorithms
 * (`x_ned = y_device`, `y_ned = x_device`, `z_ned = -z_device`, see the "Conventions" page). This
 * summary converts vectors and matrices to the axes printed on the device, which are the ones a
 * user can relate to: with `P` the axis permutation and sign change above (`P = P^-1`),
 * `v_device = P * v_ned` and `M_device = P * M_ned * P`.
 *
 * @property timestampMillis time the calibration was solved, in milliseconds since the epoch.
 * @property temperatureCelsius device (battery) temperature when it was solved, in °C, or null
 * when unknown.
 * @property accelerometer accelerometer calibration, or null when the result has none.
 * @property gyroscopeBias gyroscope bias per device axis `[x, y, z]`, in rad/s, or null when the
 * result has no gyroscope calibration.
 * @property magnetometerHardIron magnetometer hard iron per device axis `[x, y, z]`, in µT, or
 * null when the result has no magnetometer calibration.
 * @property hasNoiseProfile true when the result holds a measured noise profile.
 */
@Immutable
data class CalibrationResultSummary(
    val timestampMillis: Long,
    val temperatureCelsius: Double?,
    val accelerometer: AccelerometerSummary?,
    val gyroscopeBias: List<Double>? = null,
    val magnetometerHardIron: List<Double>? = null,
    val hasNoiseProfile: Boolean = false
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
         * Factor that converts the tesla of [CalibrationResult] to µT.
         */
        private const val MICROTESLA_PER_TESLA = 1e6

        /**
         * Builds the summary of a result.
         *
         * @param result calibration result.
         * @return summary in device axes, or null when the result has no sensor block.
         */
        fun from(result: CalibrationResult): CalibrationResultSummary? {
            val accelerometer = result.accelerometer?.let { accelerometerSummary(it) }
            val gyroscopeBias = result.gyroscope?.let {
                deviceVector(it.biasX, it.biasY, it.biasZ)
            }
            val magnetometerHardIron = result.magnetometer?.let {
                deviceVector(it.hardIronX, it.hardIronY, it.hardIronZ)
                    .map { value -> value * MICROTESLA_PER_TESLA }
            }
            if (accelerometer == null && gyroscopeBias == null && magnetometerHardIron == null) {
                return null
            }
            return CalibrationResultSummary(
                result.timestampMillis,
                result.temperatureCelsius,
                accelerometer,
                gyroscopeBias,
                magnetometerHardIron,
                result.noise != null
            )
        }

        /**
         * Converts the accelerometer block to device axes.
         *
         * @param calibration accelerometer calibration, with the model `measured = bias + Ma * f`.
         * @return its summary.
         */
        private fun accelerometerSummary(
            calibration: AccelerometerCalibration
        ): AccelerometerSummary {
            val ma = calibration.ma
            val matrix = List(9) { index ->
                val row = index / 3
                val column = index % 3
                val value = DEVICE_AXIS_SIGN[row] * DEVICE_AXIS_SIGN[column] *
                        ma.getElementAt(NED_AXIS_OF_DEVICE_AXIS[row], NED_AXIS_OF_DEVICE_AXIS[column])
                (if (row == column) value - 1.0 else value) + 0.0
            }
            return AccelerometerSummary(
                calibration.sensorType,
                deviceVector(calibration.biasX, calibration.biasY, calibration.biasZ),
                matrix
            )
        }

        /**
         * Converts a vector from NED body axes to device axes.
         *
         * @param x component along the NED body x axis.
         * @param y component along the NED body y axis.
         * @param z component along the NED body z axis.
         * @return `[x, y, z]` in device axes.
         */
        private fun deviceVector(x: Double, y: Double, z: Double): List<Double> {
            val ned = doubleArrayOf(x, y, z)
            // "+ 0.0" turns the -0.0 of a sign change into 0.0, so it is not shown as "-0.000"
            return List(3) { i -> DEVICE_AXIS_SIGN[i] * ned[NED_AXIS_OF_DEVICE_AXIS[i]] + 0.0 }
        }
    }
}

/**
 * Accelerometer block of a [CalibrationResultSummary], in device axes, for the model
 * `measured = bias + Ma * f`, where `Ma = I + S + C` holds the scale factors `S` on its diagonal
 * and the cross-couplings `C` off it.
 *
 * @property sensorType accelerometer type the calibration was solved with; it only applies to
 * measurements of this type.
 * @property bias bias per device axis `[x, y, z]`, in m/s².
 * @property scaleAndCrossCoupling `Ma - I` in device axes, row-major 3x3 and dimensionless:
 * scale factor errors on the diagonal, cross-couplings off it.
 */
@Immutable
data class AccelerometerSummary(
    val sensorType: AccelerometerSensorType,
    val bias: List<Double>,
    val scaleAndCrossCoupling: List<Double>
)
