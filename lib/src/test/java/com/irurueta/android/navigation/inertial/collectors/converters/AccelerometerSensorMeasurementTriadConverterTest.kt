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

package com.irurueta.android.navigation.inertial.collectors.converters

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.statistics.UniformRandomizer
import com.irurueta.units.AccelerationUnit
import org.junit.Assert.assertEquals
import org.junit.Test

class AccelerometerSensorMeasurementTriadConverterTest {

    @Test
    fun convert_whenNoBias_returnsExpectedTriad() {
        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val measurement = AccelerometerSensorMeasurement(ax, ay, az)
        val triad1 = AccelerationTriad()
        AccelerometerSensorMeasurementTriadConverter.convert(measurement, triad1)
        val triad2 = AccelerometerSensorMeasurementTriadConverter.convert(measurement)

        assertEquals(ax.toDouble(), triad1.valueX, 0.0)
        assertEquals(ay.toDouble(), triad1.valueY, 0.0)
        assertEquals(az.toDouble(), triad1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, triad1.unit)
        assertEquals(triad1, triad2)
    }

    @Test
    fun convert_whenBias_returnsExpectedTriad() {
        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val measurement = AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz)
        val triad1 = AccelerationTriad()
        AccelerometerSensorMeasurementTriadConverter.convert(measurement, triad1)
        val triad2 = AccelerometerSensorMeasurementTriadConverter.convert(measurement)

        assertEquals(ax.toDouble() - bx.toDouble(), triad1.valueX, 0.0)
        assertEquals(ay.toDouble() - by.toDouble(), triad1.valueY, 0.0)
        assertEquals(az.toDouble() - bz.toDouble(), triad1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, triad1.unit)
        assertEquals(triad1, triad2)
    }

    @Test
    fun convert_whenUncalibratedEqualsCalibratedPlusBias_returnsCalibrated() {
        val cx = 1.5f
        val cy = -2.25f
        val cz = 9.75f
        val bx = 0.5f
        val by = -0.25f
        val bz = 0.125f
        val measurement =
            AccelerometerSensorMeasurement(cx + bx, cy + by, cz + bz, bx, by, bz)

        val triad = AccelerometerSensorMeasurementTriadConverter.convert(measurement)

        assertEquals(cx.toDouble(), triad.valueX, 0.0)
        assertEquals(cy.toDouble(), triad.valueY, 0.0)
        assertEquals(cz.toDouble(), triad.valueZ, 0.0)
    }

    @Test
    fun convertRaw_ignoresBias() {
        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val measurement = AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz)
        val triad1 = AccelerationTriad()
        AccelerometerSensorMeasurementTriadConverter.convertRaw(measurement, triad1)
        val triad2 = AccelerometerSensorMeasurementTriadConverter.convertRaw(measurement)

        assertEquals(ax.toDouble(), triad1.valueX, 0.0)
        assertEquals(ay.toDouble(), triad1.valueY, 0.0)
        assertEquals(az.toDouble(), triad1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, triad1.unit)
        assertEquals(triad1, triad2)
    }
}
