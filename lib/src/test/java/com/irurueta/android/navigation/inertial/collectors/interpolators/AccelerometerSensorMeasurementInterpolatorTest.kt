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

package com.irurueta.android.navigation.inertial.collectors.interpolators

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.collectors.measurements.SyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.statistics.UniformRandomizer
import io.mockk.Called
import io.mockk.junit4.MockKRule
import io.mockk.mockk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test

class AccelerometerSensorMeasurementInterpolatorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    private val interpolator = AccelerometerSensorMeasurementInterpolator()

    @Test
    fun interpolateWithAge_whenEmpty_returnsAgeNotAvailable() {
        val result = AccelerometerSensorMeasurement()

        val age = interpolator.interpolateWithAge(emptyList(), 0L, result)

        assertEquals(SyncedSensorMeasurement.AGE_NOT_AVAILABLE, age)
    }

    @Test
    fun interpolateWithAge_whenBetweenMeasurements_returnsZeroAge() {
        val m1 = createMeasurement()
        val m2 = createMeasurement()
        m1.timestamp = 1000L
        m2.timestamp = 2000L
        val result = AccelerometerSensorMeasurement()

        val age = interpolator.interpolateWithAge(listOf(m1, m2), 1500L, result)

        assertEquals(0L, age)
        assertEquals(1500L, result.timestamp)
    }

    @Test
    fun interpolateWithAge_whenExactTimestamp_returnsZeroAge() {
        val m1 = createMeasurement()
        m1.timestamp = 1000L
        val result = AccelerometerSensorMeasurement()

        val age = interpolator.interpolateWithAge(listOf(m1), 1000L, result)

        assertEquals(0L, age)
        assertEquals(m1.ax, result.ax, 0.0f)
    }

    @Test
    fun interpolateWithAge_whenHeldFromPast_returnsPositiveAge() {
        val m1 = createMeasurement()
        m1.timestamp = 1000L
        val result = AccelerometerSensorMeasurement()

        val age = interpolator.interpolateWithAge(listOf(m1), 1700L, result)

        assertEquals(700L, age)
        assertEquals(1700L, result.timestamp)
        assertEquals(m1.ax, result.ax, 0.0f)
    }

    @Test
    fun interpolateWithAge_whenOnlyLaterSample_returnsNegativeAge() {
        val m1 = createMeasurement()
        m1.timestamp = 2000L
        val result = AccelerometerSensorMeasurement()

        val age = interpolator.interpolateWithAge(listOf(m1), 1000L, result)

        // sample was measured after the target, so its age is negative
        assertEquals(-1000L, age)
        assertEquals(1000L, result.timestamp)
        assertEquals(m1.ax, result.ax, 0.0f)
    }

    @Test
    fun findClosestWithAge_whenEmpty_returnsAgeNotAvailable() {
        val age = interpolator.findClosestWithAge(
            emptyList(),
            0L,
            AccelerometerSensorMeasurement()
        )

        assertEquals(SyncedSensorMeasurement.AGE_NOT_AVAILABLE, age)
    }

    @Test
    fun findClosestWithAge_whenPastAndLater_returnsExpectedAge() {
        val m1 = createMeasurement()
        m1.timestamp = 1000L
        val result = AccelerometerSensorMeasurement()

        assertEquals(300L, interpolator.findClosestWithAge(listOf(m1), 1300L, result))
        assertEquals(m1.ax, result.ax, 0.0f)
        // closest sample is later than the target, so its age is negative
        assertEquals(-500L, interpolator.findClosestWithAge(listOf(m1), 500L, result))
    }

    @Test
    fun findClosestWithAge_whenPreviousAndNext_picksSameSampleAsFindClosest() {
        val m1 = createMeasurement()
        m1.timestamp = 1000L
        val m2 = createMeasurement()
        m2.timestamp = 2000L
        val measurements = listOf(m1, m2)
        val result = AccelerometerSensorMeasurement()

        // strictly closer to the previous one
        assertEquals(400L, interpolator.findClosestWithAge(measurements, 1400L, result))
        assertEquals(1000L, result.timestamp)
        assertSame(m1, interpolator.findClosest(measurements, 1400L))

        // on a tie, and when closer to the next one, the next one is picked
        assertEquals(-500L, interpolator.findClosestWithAge(measurements, 1500L, result))
        assertEquals(2000L, result.timestamp)
        assertSame(m2, interpolator.findClosest(measurements, 1500L))

        // exact match
        assertEquals(0L, interpolator.findClosestWithAge(measurements, 2000L, result))
        assertEquals(2000L, result.timestamp)
    }

    @Test
    fun findClosest_whenEmptyMeasurements_returnsNull() {
        assertNull(interpolator.findClosest(emptyList(), 0L))
    }

    @Test
    fun findClosest_whenTimestampBeforeMeasurements_returnsFirstMeasurement() {
        val timestamp = System.nanoTime()
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)

        val closest = interpolator.findClosest(measurements, timestamp)

        assertEquals(measurement1, closest)
    }

    @Test
    fun findClosest_whenTimestampAfterMeasurements_returnsSecondMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val timestamp = System.nanoTime()

        val closest = interpolator.findClosest(measurements, timestamp)

        assertEquals(measurement2, closest)
    }

    @Test
    fun findClosest_whenTimestampBetweenMeasurementsAndCloseToFirstMeasurement_returnsFirstMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val timestamp = measurement1.timestamp + 1

        val closest = interpolator.findClosest(measurements, timestamp)

        assertEquals(measurement1, closest)
    }

    @Test
    fun findClosest_whenTimestampBetweenMeasurementsAndCloseToSecondMeasurement_returnsSecondMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val timestamp = measurement2.timestamp - 1

        val closest = interpolator.findClosest(measurements, timestamp)

        assertEquals(measurement2, closest)
    }

    @Test
    fun findClosest_whenUnorderedMeasurements_returnsExpectedMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurement3 = createMeasurement()
        val measurements = listOf(measurement3, measurement2, measurement1)
        val timestamp = measurement2.timestamp

        val closest = interpolator.findClosest(measurements, timestamp)

        assertEquals(measurement2, closest)
    }

    @Test
    fun interpolate_whenEmptyMeasurements_returnsFalse() {
        val result = mockk<AccelerometerSensorMeasurement>()
        assertFalse(interpolator.interpolate(emptyList(), 0L, result))

        verify { result wasNot Called }
    }

    @Test
    fun interpolate_whenTimestampBeforeMeasurements_returnsFirstMeasurement() {
        val timestamp = System.nanoTime()
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val expected = measurement1.copy()
        expected.timestamp = timestamp
        assertEquals(expected, result)
    }

    @Test
    fun interpolate_whenTimestampAfterMeasurements_returnsSecondMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val timestamp = System.nanoTime()

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val expected = measurement2.copy()
        expected.timestamp = timestamp
        assertEquals(expected, result)
    }

    @Test
    fun interpolate_whenTimestampBetweenMeasurements_returnsExpectedMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val diff = (measurement2.timestamp - measurement1.timestamp) / 2
        val timestamp = measurement1.timestamp + diff
        val alpha =
            (timestamp - measurement1.timestamp).toFloat() / (measurement2.timestamp - measurement1.timestamp).toFloat()

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val ax = measurement1.ax + alpha * (measurement2.ax - measurement1.ax)
        val ay = measurement1.ay + alpha * (measurement2.ay - measurement1.ay)
        val az = measurement1.az + alpha * (measurement2.az - measurement1.az)
        val bx = measurement1.bx!! + alpha * (measurement2.bx!! - measurement1.bx!!)
        val by = measurement1.by!! + alpha * (measurement2.by!! - measurement1.by!!)
        val bz = measurement1.bz!! + alpha * (measurement2.bz!! - measurement1.bz!!)
        assertEquals(ax, result.ax, ABSOLUTE_ERROR)
        assertEquals(ay, result.ay, ABSOLUTE_ERROR)
        assertEquals(az, result.az, ABSOLUTE_ERROR)
        assertEquals(bx, result.bx!!, ABSOLUTE_ERROR)
        assertEquals(by, result.by!!, ABSOLUTE_ERROR)
        assertEquals(bz, result.bz!!, ABSOLUTE_ERROR)
        assertEquals(timestamp, result.timestamp)
        assertEquals(SensorAccuracy.HIGH, result.accuracy)
        assertEquals(AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED, result.sensorType)
        assertEquals(SensorCoordinateSystem.ENU, result.sensorCoordinateSystem)
    }

    @Test
    fun interpolate_whenTimestampBetweenMeasurementsWithoutBiasInAllMeasurements_returnsExpectedMeasurement() {
        val measurement1 = createMeasurement(false)
        val measurement2 = createMeasurement(false)
        val measurements = listOf(measurement1, measurement2)
        val diff = (measurement2.timestamp - measurement1.timestamp) / 2
        val timestamp = measurement1.timestamp + diff
        val alpha =
            (timestamp - measurement1.timestamp).toFloat() / (measurement2.timestamp - measurement1.timestamp).toFloat()

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val ax = measurement1.ax + alpha * (measurement2.ax - measurement1.ax)
        val ay = measurement1.ay + alpha * (measurement2.ay - measurement1.ay)
        val az = measurement1.az + alpha * (measurement2.az - measurement1.az)
        assertEquals(ax, result.ax, ABSOLUTE_ERROR)
        assertEquals(ay, result.ay, ABSOLUTE_ERROR)
        assertEquals(az, result.az, ABSOLUTE_ERROR)
        assertNull(result.bx)
        assertNull(result.by)
        assertNull(result.bz)
        assertEquals(timestamp, result.timestamp)
        assertEquals(SensorAccuracy.HIGH, result.accuracy)
        assertEquals(AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED, result.sensorType)
        assertEquals(SensorCoordinateSystem.ENU, result.sensorCoordinateSystem)
    }

    @Test
    fun interpolate_whenTimestampBetweenMeasurementsWithoutBiasInSecondsMeasurement_returnsExpectedMeasurement() {
        val measurement1 = createMeasurement(true)
        val measurement2 = createMeasurement(false)
        val measurements = listOf(measurement1, measurement2)
        val diff = (measurement2.timestamp - measurement1.timestamp) / 2
        val timestamp = measurement1.timestamp + diff
        val alpha =
            (timestamp - measurement1.timestamp).toFloat() / (measurement2.timestamp - measurement1.timestamp).toFloat()

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val ax = measurement1.ax + alpha * (measurement2.ax - measurement1.ax)
        val ay = measurement1.ay + alpha * (measurement2.ay - measurement1.ay)
        val az = measurement1.az + alpha * (measurement2.az - measurement1.az)
        assertEquals(ax, result.ax, ABSOLUTE_ERROR)
        assertEquals(ay, result.ay, ABSOLUTE_ERROR)
        assertEquals(az, result.az, ABSOLUTE_ERROR)
        assertNull(result.bx)
        assertNull(result.by)
        assertNull(result.bz)
        assertEquals(timestamp, result.timestamp)
        assertEquals(SensorAccuracy.HIGH, result.accuracy)
        assertEquals(AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED, result.sensorType)
        assertEquals(SensorCoordinateSystem.ENU, result.sensorCoordinateSystem)
    }

    @Test
    fun interpolate_whenTimestampInFirstMeasurement_returnsExpectedMeasurement() {
        val measurement1 = createMeasurement()
        val measurement2 = createMeasurement()
        val measurements = listOf(measurement1, measurement2)
        val timestamp = measurement1.timestamp

        val result = AccelerometerSensorMeasurement()
        assertTrue(interpolator.interpolate(measurements, timestamp, result))

        val ax = measurement1.ax
        val ay = measurement1.ay
        val az = measurement1.az
        val bx = measurement1.bx!!
        val by = measurement1.by!!
        val bz = measurement1.bz!!
        assertEquals(ax, result.ax, ABSOLUTE_ERROR)
        assertEquals(ay, result.ay, ABSOLUTE_ERROR)
        assertEquals(az, result.az, ABSOLUTE_ERROR)
        assertEquals(bx, result.bx!!, ABSOLUTE_ERROR)
        assertEquals(by, result.by!!, ABSOLUTE_ERROR)
        assertEquals(bz, result.bz!!, ABSOLUTE_ERROR)
        assertEquals(timestamp, result.timestamp)
        assertEquals(SensorAccuracy.HIGH, result.accuracy)
        assertEquals(AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED, result.sensorType)
        assertEquals(SensorCoordinateSystem.ENU, result.sensorCoordinateSystem)
    }

    companion object {
        const val ABSOLUTE_ERROR = 1e-5f

        private fun createMeasurement(withBias: Boolean = true): AccelerometerSensorMeasurement {
            val randomizer = UniformRandomizer()
            val ax = randomizer.nextFloat()
            val ay = randomizer.nextFloat()
            val az = randomizer.nextFloat()
            val bx = if (withBias) {
                randomizer.nextFloat()
            } else {
                null
            }
            val by = if (withBias) {
                randomizer.nextFloat()
            } else {
                null
            }
            val bz = if (withBias) {
                randomizer.nextFloat()
            } else {
                null
            }
            val timestamp = System.nanoTime()
            return AccelerometerSensorMeasurement(
                ax,
                ay,
                az,
                bx,
                by,
                bz,
                timestamp,
                SensorAccuracy.HIGH,
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
                SensorCoordinateSystem.ENU
            )
        }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}