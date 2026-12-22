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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.GyroscopeCalibration
import com.irurueta.android.navigation.inertial.calibration.MagnetometerCalibration
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of [CalibrationResultSummary], which converts a calibration result from the NED
 * body axes of the library (`x_ned = y_device`, `y_ned = x_device`, `z_ned = -z_device`) to device
 * axes.
 */
class CalibrationResultSummaryTest {

    @Test
    fun from_convertsBiasAndMatrixToDeviceAxes() {
        // Ma = I + M, with M_ned[r][c] = 0.001 * (10 * (r + 1) + (c + 1)) so every entry is distinct
        val ma = Matrix(3, 3)
        for (r in 0 until 3) {
            for (c in 0 until 3) {
                ma.setElementAt(r, c, (if (r == c) 1.0 else 0.0) + 0.001 * (10 * (r + 1) + (c + 1)))
            }
        }
        val result = CalibrationResult(
            accelerometer = AccelerometerCalibration(
                0.1, 0.2, 0.3, ma, AccelerometerSensorType.ACCELEROMETER
            ),
            timestampMillis = 42L,
            temperatureCelsius = 25.0
        )

        val summary = requireNotNull(CalibrationResultSummary.from(result))

        assertEquals(42L, summary.timestampMillis)
        assertEquals(25.0, requireNotNull(summary.temperatureCelsius), 0.0)
        val accelerometer = requireNotNull(summary.accelerometer)
        assertEquals(AccelerometerSensorType.ACCELEROMETER, accelerometer.sensorType)
        // device x = ned y, device y = ned x, device z = -ned z
        assertEquals(listOf(0.2, 0.1, -0.3), accelerometer.bias)
        // M_device[i][j] = s_i s_j M_ned[p(i)][p(j)], p = (1, 0, 2), s = (1, 1, -1)
        val expected = listOf(
            0.022, 0.021, -0.023,
            0.012, 0.011, -0.013,
            -0.032, -0.031, 0.033
        )
        for (i in 0 until 9) {
            assertEquals("element $i", expected[i], accelerometer.scaleAndCrossCoupling[i], 1e-12)
        }
    }

    @Test
    fun from_withIdentityMatrix_hasNoScaleOrCrossCoupling() {
        val result = CalibrationResult(accelerometer = AccelerometerCalibration())

        val summary = requireNotNull(CalibrationResultSummary.from(result))

        assertEquals(List(9) { 0.0 }, summary.accelerometer?.scaleAndCrossCoupling)
        assertNull(summary.temperatureCelsius)
        assertNull(summary.gyroscopeBias)
        assertNull(summary.magnetometerHardIron)
        assertFalse(summary.hasNoiseProfile)
    }

    @Test
    fun from_convertsGyroscopeAndMagnetometerToDeviceAxes() {
        val result = CalibrationResult(
            gyroscope = GyroscopeCalibration(0.01, 0.02, 0.03),
            magnetometer = MagnetometerCalibration(1e-5, 2e-5, 3e-5),
            noise = SensorNoiseProfile(gyroscopeStandardDeviation = 0.001)
        )

        val summary = requireNotNull(CalibrationResultSummary.from(result))

        assertNull(summary.accelerometer)
        assertEquals(listOf(0.02, 0.01, -0.03), summary.gyroscopeBias)
        val hardIron = requireNotNull(summary.magnetometerHardIron)
        for ((i, expected) in listOf(20.0, 10.0, -30.0).withIndex()) {
            assertEquals("axis $i", expected, hardIron[i], 1e-9)
        }
        assertTrue(summary.hasNoiseProfile)
    }

    @Test
    fun from_withoutSensorBlocks_returnsNull() {
        assertNull(CalibrationResultSummary.from(CalibrationResult()))
    }
}
