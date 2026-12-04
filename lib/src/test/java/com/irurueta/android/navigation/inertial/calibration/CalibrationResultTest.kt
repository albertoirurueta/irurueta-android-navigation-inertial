/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.android.navigation.inertial.calibration

import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.algebra.Matrix
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.util.Properties

class CalibrationResultTest {

    @Test
    fun defaults_haveNoBlocks() {
        val result = CalibrationResult()

        assertNull(result.accelerometer)
        assertNull(result.gyroscope)
        assertNull(result.magnetometer)
        assertNull(result.temperatureCelsius)
        assertNull(result.noise)
        assertEquals(0L, result.timestampMillis)
    }

    @Test
    fun blockDefaults_areIdentityAndZero() {
        assertEquals(Matrix.identity(3, 3), AccelerometerCalibration().ma)
        assertEquals(Matrix(3, 3), GyroscopeCalibration().gg)
        assertEquals(1.0, MagnetometerCalibration().mm.getElementAt(2, 2), 0.0)
    }

    @Test
    fun roundTrip_whenFull_isLossless() {
        val result = full()

        assertEquals(result, CalibrationResult.fromProperties(result.toProperties()))
    }

    @Test
    fun saveLoad_whenFull_isLossless() {
        val result = full()
        val out = ByteArrayOutputStream()

        result.save(out)
        val restored = CalibrationResult.load(ByteArrayInputStream(out.toByteArray()))

        assertEquals(result, restored)
    }

    @Test
    fun roundTrip_whenPartial_restoresMissingBlocksAsNull() {
        val result = CalibrationResult(
            gyroscope = GyroscopeCalibration(biasX = 1e-3),
            timestampMillis = 5L
        )

        val restored = CalibrationResult.fromProperties(result.toProperties())

        assertEquals(result, restored)
        assertNull(restored.accelerometer)
        assertNull(restored.magnetometer)
        assertNull(restored.noise)
        assertNull(restored.temperatureCelsius)
    }

    @Test
    fun roundTrip_whenPartialNoise_keepsNullFields() {
        val result = CalibrationResult(noise = SensorNoiseProfile(gyroscopePsd = 3e-9))

        assertEquals(result, CalibrationResult.fromProperties(result.toProperties()))
    }

    @Test
    fun fromProperties_whenUnknownKeys_ignoresThem() {
        val p = CalibrationResult(timestampMillis = 1L).toProperties()
        p.setProperty("future.block", "x")

        assertEquals(CalibrationResult(timestampMillis = 1L), CalibrationResult.fromProperties(p))
    }

    @Test
    fun constructors_whenInvalid_throw() {
        assertThrows { AccelerometerCalibration(biasX = Double.NaN) }
        assertThrows { AccelerometerCalibration(ma = Matrix(1, 1)) }
        assertThrows { GyroscopeCalibration(biasY = Double.POSITIVE_INFINITY) }
        assertThrows { GyroscopeCalibration(gg = Matrix(3, 4)) }
        assertThrows { MagnetometerCalibration(hardIronZ = Double.NEGATIVE_INFINITY) }
        assertThrows { MagnetometerCalibration(mm = matrix(*DoubleArray(9) { Double.NaN })) }
        assertThrows { CalibrationResult(temperatureCelsius = Double.NaN) }
    }

    @Test
    fun fromProperties_whenVersionMismatchOrMissing_throws() {
        val p = full().toProperties()
        p.setProperty("version", "999")
        assertThrows { CalibrationResult.fromProperties(p) }

        p.remove("version")
        assertThrows { CalibrationResult.fromProperties(p) }
    }

    @Test
    fun fromProperties_whenCorruptOrIncomplete_throws() {
        val bad = full().toProperties()
        bad.setProperty("accelerometer.biasX", "abc")
        assertThrows { CalibrationResult.fromProperties(bad) }

        val incomplete = full().toProperties()
        incomplete.remove("gyroscope.gg.4")
        assertThrows { CalibrationResult.fromProperties(incomplete) }

        val noTimestamp = Properties()
        noTimestamp.setProperty("version", "1")
        assertThrows { CalibrationResult.fromProperties(noTimestamp) }

        val nan = full().toProperties()
        nan.setProperty("magnetometer.hardIronX", "NaN")
        assertThrows { CalibrationResult.fromProperties(nan) }
    }

    @Test
    fun toProperties_containsVersion() {
        assertEquals("1", CalibrationResult().toProperties().getProperty("version"))
        assertTrue(CalibrationResult.VERSION == 1)
    }

    @Test
    fun roundTrip_keepsSensorTypes() {
        val result = CalibrationResult(
            accelerometer = AccelerometerCalibration(
                sensorType = AccelerometerSensorType.ACCELEROMETER
            ),
            gyroscope = GyroscopeCalibration(sensorType = GyroscopeSensorType.GYROSCOPE),
            magnetometer = MagnetometerCalibration(
                sensorType = MagnetometerSensorType.MAGNETOMETER
            )
        )

        val restored = CalibrationResult.fromProperties(result.toProperties())

        assertEquals(AccelerometerSensorType.ACCELEROMETER, restored.accelerometer?.sensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, restored.gyroscope?.sensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, restored.magnetometer?.sensorType)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            AccelerometerCalibration().sensorType
        )
    }

    @Test
    fun fromProperties_whenSensorTypeMissingOrUnknown_throws() {
        val missing = full().toProperties()
        missing.remove("gyroscope.sensorType")
        assertThrows { CalibrationResult.fromProperties(missing) }

        val unknown = full().toProperties()
        unknown.setProperty("accelerometer.sensorType", "OTHER")
        assertThrows { CalibrationResult.fromProperties(unknown) }
    }

    @Test
    fun requireSensorTypes_whenCalibratedSensorHasAnotherType_throws() {
        val result = full()

        // same types, and sensors that are not used
        result.requireSensorTypes(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        )
        result.requireSensorTypes()

        assertThrows {
            result.requireSensorTypes(accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER)
        }
        assertThrows {
            result.requireSensorTypes(gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE)
        }
        assertThrows {
            result.requireSensorTypes(magnetometerSensorType = MagnetometerSensorType.MAGNETOMETER)
        }

        // a sensor without a block is never rejected
        CalibrationResult(gyroscope = GyroscopeCalibration()).requireSensorTypes(
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER,
            magnetometerSensorType = MagnetometerSensorType.MAGNETOMETER
        )
    }

    @Test
    fun blocks_copyTheirMatricesAndReturnCopies() {
        val ma = matrix(2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0)
        val calibration = AccelerometerCalibration(ma = ma)

        // the block does not keep the instance it was given
        ma.setElementAt(0, 0, 5.0)
        assertEquals(2.0, calibration.ma.getElementAt(0, 0), 0.0)

        // and does not hand out its own
        calibration.ma.setElementAt(0, 0, 7.0)
        assertEquals(2.0, calibration.ma.getElementAt(0, 0), 0.0)

        val result = Matrix(1, 1)
        calibration.getMa(result)
        assertEquals(calibration.ma, result)

        val gyroscope = GyroscopeCalibration(gg = matrix(*DoubleArray(9) { it.toDouble() }))
        gyroscope.gg.setElementAt(0, 1, 9.0)
        gyroscope.mg.setElementAt(0, 0, 9.0)
        assertEquals(1.0, gyroscope.gg.getElementAt(0, 1), 0.0)
        assertEquals(1.0, gyroscope.mg.getElementAt(0, 0), 0.0)
        gyroscope.getMg(result)
        assertEquals(Matrix.identity(3, 3), result)
        gyroscope.getGg(result)
        assertEquals(gyroscope.gg, result)

        val magnetometer = MagnetometerCalibration()
        magnetometer.mm.setElementAt(0, 0, 9.0)
        assertEquals(1.0, magnetometer.mm.getElementAt(0, 0), 0.0)
        magnetometer.getMm(result)
        assertEquals(Matrix.identity(3, 3), result)
    }

    @Test
    fun blocks_equalsHashCodeAndToString_useValues() {
        val a = full()
        val b = full()

        assertEquals(a.accelerometer, b.accelerometer)
        assertEquals(a.accelerometer.hashCode(), b.accelerometer.hashCode())
        assertEquals(a.gyroscope, b.gyroscope)
        assertEquals(a.gyroscope.hashCode(), b.gyroscope.hashCode())
        assertEquals(a.magnetometer, b.magnetometer)
        assertEquals(a.magnetometer.hashCode(), b.magnetometer.hashCode())

        assertNotEquals(a.accelerometer, AccelerometerCalibration())
        assertNotEquals(a.gyroscope, GyroscopeCalibration())
        assertNotEquals(a.magnetometer, MagnetometerCalibration())
        assertNotEquals(a.accelerometer, Any())

        assertTrue(a.accelerometer.toString().contains("1.001"))
        assertTrue(a.gyroscope.toString().contains("GyroscopeCalibration"))
        assertTrue(a.magnetometer.toString().contains("1.1"))
    }

    private fun matrix(vararg values: Double): Matrix {
        val result = Matrix(3, 3)
        result.fromArray(values, false)
        return result
    }

    private fun full() = CalibrationResult(
        accelerometer = AccelerometerCalibration(
            0.1, -0.2, 0.30000000000000004,
            matrix(1.001, 0.002, -0.003, 0.0, 0.999, 1e-4, 0.0, 0.0, 1.0 / 3.0)
        ),
        gyroscope = GyroscopeCalibration(
            1e-3, -2e-3, 3e-3,
            matrix(1.0, 1e-3, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            matrix(*DoubleArray(9) { it * 1e-5 })
        ),
        magnetometer = MagnetometerCalibration(
            1.5e-5, -2.5e-5, 3.5e-5,
            matrix(1.1, 0.0, 0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0)
        ),
        timestampMillis = 1_700_000_000_123L,
        temperatureCelsius = 23.456789,
        noise = SensorNoiseProfile(0.01, 0.002, 1e-7, 1e-4, 1e-6, 1e-9)
    )

    private fun assertThrows(block: () -> Unit) {
        try {
            block()
            fail("Expected IllegalArgumentException")
        } catch (ignore: IllegalArgumentException) {
        }
    }
}
