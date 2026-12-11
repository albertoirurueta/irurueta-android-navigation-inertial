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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.units.MagneticFluxDensityConverter
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class InitialBiasSeederTest {

    @Test
    fun constructor_whenCreated_hasNothingSeeded() {
        val seeder = InitialBiasSeeder()

        for (triad in listOf(seeder.accelerometer, seeder.gyroscope, seeder.magnetometer)) {
            assertFalse(triad.isSeeded)
            assertNull(triad.x)
            assertNull(triad.y)
            assertNull(triad.z)
            assertFalse(triad.isXExplicit)
            assertFalse(triad.isYExplicit)
            assertFalse(triad.isZExplicit)
        }
    }

    @Test
    fun onAccelerometerMeasurement_whenUncalibratedEnu_seedsReportedBiasInNed() {
        val seeder = InitialBiasSeeder()

        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )

        // ENU to NED: x and y are swapped and z is negated
        assertTrue(seeder.accelerometer.isSeeded)
        assertEquals(0.2f.toDouble(), seeder.accelerometer.x!!, 0.0)
        assertEquals(0.1f.toDouble(), seeder.accelerometer.y!!, 0.0)
        assertEquals(-0.3f.toDouble(), seeder.accelerometer.z!!, 0.0)
        assertFalse(seeder.gyroscope.isSeeded)
        assertFalse(seeder.magnetometer.isSeeded)
    }

    @Test
    fun onAccelerometerMeasurement_whenAlreadyNed_seedsReportedBiasWithoutConverting() {
        val seeder = InitialBiasSeeder()

        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED, SensorCoordinateSystem.NED
            )
        )

        assertEquals(0.1f.toDouble(), seeder.accelerometer.x!!, 0.0)
        assertEquals(0.2f.toDouble(), seeder.accelerometer.y!!, 0.0)
        assertEquals(0.3f.toDouble(), seeder.accelerometer.z!!, 0.0)
    }

    @Test
    fun onAccelerometerMeasurement_whenCalibratedSensorType_seedsZero() {
        val seeder = InitialBiasSeeder()

        // even if a bias was reported, a calibrated sensor is assumed to be already compensated
        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER
            )
        )

        assertTrue(seeder.accelerometer.isSeeded)
        assertEquals(0.0, seeder.accelerometer.x!!, 0.0)
        assertEquals(0.0, seeder.accelerometer.y!!, 0.0)
        assertEquals(0.0, seeder.accelerometer.z!!, 0.0)
    }

    @Test
    fun onAccelerometerMeasurement_whenNoBiasReported_seedsZero() {
        val seeder = InitialBiasSeeder()

        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )

        assertEquals(0.0, seeder.accelerometer.x!!, 0.0)
        assertEquals(0.0, seeder.accelerometer.y!!, 0.0)
        assertEquals(0.0, seeder.accelerometer.z!!, 0.0)
    }

    @Test
    fun onAccelerometerMeasurement_whenAlreadySeeded_keepsFirstValue() {
        val seeder = InitialBiasSeeder()

        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )
        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.7f, 0.8f, 0.9f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )

        assertEquals(0.2f.toDouble(), seeder.accelerometer.x!!, 0.0)
        assertEquals(0.1f.toDouble(), seeder.accelerometer.y!!, 0.0)
        assertEquals(-0.3f.toDouble(), seeder.accelerometer.z!!, 0.0)
    }

    @Test
    fun onGyroscopeMeasurement_whenUncalibratedEnu_seedsReportedBiasInNed() {
        val seeder = InitialBiasSeeder()

        seeder.onGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.01f, 0.02f, 0.03f, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
        )

        assertTrue(seeder.gyroscope.isSeeded)
        assertEquals(0.02f.toDouble(), seeder.gyroscope.x!!, 0.0)
        assertEquals(0.01f.toDouble(), seeder.gyroscope.y!!, 0.0)
        assertEquals(-0.03f.toDouble(), seeder.gyroscope.z!!, 0.0)
        assertFalse(seeder.accelerometer.isSeeded)
    }

    @Test
    fun onGyroscopeMeasurement_whenCalibratedSensorType_seedsZero() {
        val seeder = InitialBiasSeeder()

        seeder.onGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.01f, 0.02f, 0.03f, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE
            )
        )

        assertEquals(0.0, seeder.gyroscope.x!!, 0.0)
        assertEquals(0.0, seeder.gyroscope.y!!, 0.0)
        assertEquals(0.0, seeder.gyroscope.z!!, 0.0)
    }

    @Test
    fun onGyroscopeMeasurement_whenAlreadySeeded_keepsFirstValue() {
        val seeder = InitialBiasSeeder()

        seeder.onGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.01f, 0.02f, 0.03f, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
        )
        seeder.onGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.5f, 0.6f, 0.7f, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
        )

        assertEquals(0.02f.toDouble(), seeder.gyroscope.x!!, 0.0)
    }

    @Test
    fun onMagnetometerMeasurement_whenUncalibratedEnu_seedsReportedHardIronInNedAndTesla() {
        val seeder = InitialBiasSeeder()

        seeder.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, 1.0f, 2.0f, 3.0f, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
        )

        // reported in micro Teslas and ENU, seeded in Teslas and NED
        assertTrue(seeder.magnetometer.isSeeded)
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            seeder.magnetometer.x!!,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(1.0),
            seeder.magnetometer.y!!,
            ABSOLUTE_ERROR
        )
        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(-3.0),
            seeder.magnetometer.z!!,
            ABSOLUTE_ERROR
        )
        assertFalse(seeder.accelerometer.isSeeded)
    }

    @Test
    fun onMagnetometerMeasurement_whenCalibratedSensorTypeOrNoHardIron_seedsZero() {
        val calibrated = InitialBiasSeeder()
        calibrated.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, 1.0f, 2.0f, 3.0f, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER
            )
        )
        assertEquals(0.0, calibrated.magnetometer.x!!, 0.0)
        assertEquals(0.0, calibrated.magnetometer.y!!, 0.0)
        assertEquals(0.0, calibrated.magnetometer.z!!, 0.0)

        val noHardIron = InitialBiasSeeder()
        noHardIron.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, null, null, null, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
        )
        assertEquals(0.0, noHardIron.magnetometer.x!!, 0.0)
        assertEquals(0.0, noHardIron.magnetometer.y!!, 0.0)
        assertEquals(0.0, noHardIron.magnetometer.z!!, 0.0)
    }

    @Test
    fun onMagnetometerMeasurement_whenAlreadySeeded_keepsFirstValue() {
        val seeder = InitialBiasSeeder()

        seeder.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, 1.0f, 2.0f, 3.0f, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
        )
        seeder.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, 5.0f, 6.0f, 7.0f, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
        )

        assertEquals(
            MagneticFluxDensityConverter.microTeslaToTesla(2.0),
            seeder.magnetometer.x!!,
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun reset_whenSeeded_clearsSeededValuesButKeepsExplicitFlags() {
        val seeder = InitialBiasSeeder()
        seeder.accelerometer.isXExplicit = true
        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.1f, 0.2f, 0.3f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )
        seeder.onGyroscopeMeasurement(
            GyroscopeSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.01f, 0.02f, 0.03f, TIMESTAMP, SensorAccuracy.HIGH,
                GyroscopeSensorType.GYROSCOPE_UNCALIBRATED
            )
        )
        seeder.onMagnetometerMeasurement(
            MagnetometerSensorMeasurement(
                20.0f, 30.0f, 40.0f, 1.0f, 2.0f, 3.0f, TIMESTAMP, SensorAccuracy.HIGH,
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
            )
        )

        seeder.reset()

        for (triad in listOf(seeder.accelerometer, seeder.gyroscope, seeder.magnetometer)) {
            assertFalse(triad.isSeeded)
            assertNull(triad.x)
            assertNull(triad.y)
            assertNull(triad.z)
        }
        assertTrue(seeder.accelerometer.isXExplicit)

        // it can be seeded again after reset
        seeder.onAccelerometerMeasurement(
            AccelerometerSensorMeasurement(
                1.0f, 2.0f, 3.0f, 0.7f, 0.8f, 0.9f, TIMESTAMP, SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
            )
        )
        assertEquals(0.8f.toDouble(), seeder.accelerometer.x!!, 0.0)
    }

    private companion object {
        const val TIMESTAMP = 1_000_000L

        const val ABSOLUTE_ERROR = 1e-15
    }
}
