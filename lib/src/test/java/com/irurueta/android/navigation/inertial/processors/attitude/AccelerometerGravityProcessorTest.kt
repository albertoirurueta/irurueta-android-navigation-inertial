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

package com.irurueta.android.navigation.inertial.processors.attitude

import android.hardware.SensorManager
import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.MeanAveragingFilter
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import com.irurueta.statistics.UniformRandomizer
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit
import io.mockk.Called
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.slot
import io.mockk.spyk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test

class AccelerometerGravityProcessorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var listener:
            BaseGravityProcessor.OnProcessedListener<AccelerometerSensorMeasurement>

    @MockK
    private lateinit var location: Location

    @Test
    fun constructor_whenNoParameters_returnsExpectedValues() {
        val processor = AccelerometerGravityProcessor()

        assertNotNull(processor.averagingFilter)
        assertTrue(processor.averagingFilter is LowPassAveragingFilter)
        assertNull(processor.location)
        assertTrue(processor.adjustGravityNorm)
        assertNull(processor.processorListener)
        assertEquals(0.0, processor.gx, 0.0)
        assertEquals(0.0, processor.gy, 0.0)
        assertEquals(0.0, processor.gz, 0.0)
        val gravity1 = processor.gravity
        assertEquals(AccelerationTriad(), gravity1)
        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
        assertEquals(0L, processor.timestamp)
        assertNull(processor.accuracy)
    }

    @Test
    fun constructor_whenAllParameters_returnsExpectedValues() {
        val averagingFilter =
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        val location = getLocation()
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            location,
            adjustGravityNorm = false,
            processorListener = listener
        )

        assertSame(averagingFilter, processor.averagingFilter)
        assertSame(location, processor.location)
        assertFalse(processor.adjustGravityNorm)
        assertSame(listener, processor.processorListener)
        assertEquals(0.0, processor.gx, 0.0)
        assertEquals(0.0, processor.gy, 0.0)
        assertEquals(0.0, processor.gz, 0.0)
        val gravity1 = processor.gravity
        assertEquals(AccelerationTriad(), gravity1)
        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
        assertEquals(0L, processor.timestamp)
        assertNull(processor.accuracy)
    }

    @Test
    fun location_setsExpectedValue() {
        val processor = AccelerometerGravityProcessor()

        // default value
        assertNull(processor.location)

        // set new value
        val location = getLocation()
        processor.location = location

        // check
        assertSame(location, processor.location)
    }

    @Test
    fun adjustGravityNorm_setsExpectedValue() {
        val processor = AccelerometerGravityProcessor()

        // check default value
        assertTrue(processor.adjustGravityNorm)

        // set new value
        processor.adjustGravityNorm = false

        // check
        @Suppress("KotlinConstantConditions")
        assertFalse(processor.adjustGravityNorm)
    }

    @Test
    fun processorListener_setsExpectedValue() {
        val processor = AccelerometerGravityProcessor()

        // check default value
        assertNull(processor.processorListener)

        // set new value
        processor.processorListener = listener

        // check
        assertSame(listener, processor.processorListener)
    }

    @Test
    fun getNedPosition_whenNoLocation_returnsExpectedValue() {
        val processor = AccelerometerGravityProcessor()

        assertFalse(processor.getNedPosition(NEDPosition()))
    }

    @Test
    fun getNedPosition_whenLocation_returnsExpectedValue() {
        val location = getLocation()
        val processor = AccelerometerGravityProcessor(location = location)

        val nedPosition = NEDPosition()
        assertTrue(processor.getNedPosition(nedPosition))

        assertEquals(nedPosition, location.toNEDPosition())
    }

    @Test
    fun process_whenNotEnoughMeasurements_doesNotSetExpectedValuesOrNotify() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp = System.nanoTime()
        val measurement =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp, SensorAccuracy.HIGH)

        assertFalse(processor.process(measurement))

        // check
        val inputSlot = slot<AccelerationTriad>()
        val outputSlot = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot),
                capture(outputSlot),
                timestamp
            )
        }

        assertEquals(measurement.toNed().toTriad(), inputSlot.captured)
        assertEquals(AccelerationTriad(), outputSlot.captured)

        verify { listener wasNot Called }

        assertEquals(0.0, processor.gx, 0.0)
        assertEquals(0.0, processor.gy, 0.0)
        assertEquals(0.0, processor.gz, 0.0)
        val gravity1 = processor.gravity
        assertEquals(AccelerationTriad(), gravity1)
        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
        assertEquals(0L, processor.timestamp)
        assertNull(processor.accuracy)
    }

    @Test
    fun process_whenEnoughMeasurementsAndBiasAvailable_setsExpectedValuesAndNotifies() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp1, SensorAccuracy.HIGH)

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp2, SensorAccuracy.HIGH)

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                outputSlot2.captured.valueX,
                outputSlot2.captured.valueY,
                outputSlot2.captured.valueZ,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        assertEquals(outputSlot2.captured.valueX, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
    }

    @Test
    fun process_whenEnoughMeasurementsAndBiasNotAvailable_setsExpectedValuesAndNotifies() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(
                ax,
                ay,
                az,
                timestamp = timestamp1,
                accuracy = SensorAccuracy.HIGH
            )

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(
                ax,
                ay,
                az,
                timestamp = timestamp2,
                accuracy = SensorAccuracy.HIGH
            )

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                outputSlot2.captured.valueX,
                outputSlot2.captured.valueY,
                outputSlot2.captured.valueZ,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        assertEquals(outputSlot2.captured.valueX, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
    }

    @Test
    fun process_whenGravityNormAdjustedAndNoLocation_setsExpectedValuesAndNotifies() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = true,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp1, SensorAccuracy.HIGH)

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1, timestamp1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp2, SensorAccuracy.HIGH)

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertNotEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                processor.gx,
                processor.gy,
                processor.gz,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        val factor = SensorManager.GRAVITY_EARTH / outputSlot2.captured.norm
        assertEquals(outputSlot2.captured.valueX * factor, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY * factor, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ * factor, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)

        val norm = gravity1.norm
        assertEquals(norm, processor.gravityNorm, 0.0)
    }

    @Test
    fun process_whenGravityNormAdjustedAndLocation_setsExpectedValuesAndNotifies() {
        val location = getLocation()
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            location = location,
            adjustGravityNorm = true,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp1, SensorAccuracy.HIGH)

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1, timestamp1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp2, SensorAccuracy.HIGH)

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertNotEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                processor.gx,
                processor.gy,
                processor.gz,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        val factor =
            NEDGravityEstimator.estimateGravityAndReturnNew(location.toNEDPosition()).norm / outputSlot2.captured.norm
        assertEquals(outputSlot2.captured.valueX * factor, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY * factor, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ * factor, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)

        val norm = gravity1.norm
        assertEquals(norm, processor.gravityNorm, 0.0)
    }

    @Test
    fun process_whenProvidedTimestamp_setsExpectedValuesAndNotifies() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp1, SensorAccuracy.HIGH)

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1, timestamp1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp2, SensorAccuracy.HIGH)

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                outputSlot2.captured.valueX,
                outputSlot2.captured.valueY,
                outputSlot2.captured.valueZ,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        assertEquals(outputSlot2.captured.valueX, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
    }

    @Test
    fun process_whenNoListener_setsExpectedValues() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val bx = randomizer.nextFloat()
        val by = randomizer.nextFloat()
        val bz = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp1, SensorAccuracy.HIGH)

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 =
            AccelerometerSensorMeasurement(ax, ay, az, bx, by, bz, timestamp2, SensorAccuracy.HIGH)

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify { listener wasNot Called }

        assertEquals(outputSlot2.captured.valueX, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)
    }

    @Test
    fun reset_setsInitialValue() {
        val averagingFilter = spyk(
            MeanAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        )
        val processor = AccelerometerGravityProcessor(
            averagingFilter,
            adjustGravityNorm = false,
            processorListener = listener
        )

        val randomizer = UniformRandomizer()
        val ax = randomizer.nextFloat()
        val ay = randomizer.nextFloat()
        val az = randomizer.nextFloat()
        val timestamp1 = System.nanoTime()
        val measurement1 = AccelerometerSensorMeasurement(
            ax,
            ay,
            az,
            timestamp = timestamp1,
            accuracy = SensorAccuracy.HIGH
        )

        // first measurement returns false because averaging filter needs to initialize
        assertFalse(processor.process(measurement1, timestamp1))

        // check
        val inputSlot1 = slot<AccelerationTriad>()
        val outputSlot1 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot1),
                capture(outputSlot1),
                timestamp1
            )
        }

        assertEquals(measurement1.toNed().toTriad(), inputSlot1.captured)
        assertEquals(AccelerationTriad(), outputSlot1.captured)

        // seconds measurement already has an initialized averaging filter
        val timestamp2 = timestamp1 + TIME_INTERVAL_NANOS
        val measurement2 = AccelerometerSensorMeasurement(
            ax,
            ay,
            az,
            timestamp = timestamp2,
            accuracy = SensorAccuracy.HIGH
        )

        assertTrue(processor.process(measurement2, timestamp2))

        // check
        val inputSlot2 = slot<AccelerationTriad>()
        val outputSlot2 = slot<AccelerationTriad>()
        verify(exactly = 1) {
            averagingFilter.filter(
                capture(inputSlot2),
                capture(outputSlot2),
                timestamp2
            )
        }

        assertEquals(measurement2.toNed().toTriad(), inputSlot2.captured)
        assertEquals(
            AccelerationTriad(processor.gx, processor.gy, processor.gz),
            outputSlot2.captured
        )

        verify(exactly = 1) {
            listener.onProcessed(
                processor,
                outputSlot2.captured.valueX,
                outputSlot2.captured.valueY,
                outputSlot2.captured.valueZ,
                timestamp2,
                SensorAccuracy.HIGH
            )
        }

        assertEquals(outputSlot2.captured.valueX, processor.gx, 0.0)
        assertEquals(outputSlot2.captured.valueY, processor.gy, 0.0)
        assertEquals(outputSlot2.captured.valueZ, processor.gz, 0.0)
        assertEquals(timestamp2, processor.timestamp)
        assertEquals(SensorAccuracy.HIGH, processor.accuracy)

        val gravity1 = processor.gravity
        assertEquals(processor.gx, gravity1.valueX, 0.0)
        assertEquals(processor.gy, gravity1.valueY, 0.0)
        assertEquals(processor.gz, gravity1.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity2 = AccelerationTriad()
        processor.getGravity(gravity2)
        assertEquals(gravity1, gravity2)

        // reset
        processor.reset()

        assertEquals(0.0, processor.gx, 0.0)
        assertEquals(0.0, processor.gy, 0.0)
        assertEquals(0.0, processor.gz, 0.0)
        assertEquals(0L, processor.timestamp)
        assertNull(processor.accuracy)

        val gravity3 = processor.gravity
        assertEquals(0.0, gravity3.valueX, 0.0)
        assertEquals(0.0, gravity3.valueY, 0.0)
        assertEquals(0.0, gravity3.valueZ, 0.0)
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, gravity1.unit)

        val gravity4 = AccelerationTriad()
        processor.getGravity(gravity4)
        assertEquals(gravity3, gravity4)

        assertEquals(0.0, processor.gravityNorm, 0.0)

    }

    @Test
    fun expectedGravityNorm_whenNoLocation_returnsDefaultEarthGravityNorm() {
        val processor = AccelerometerGravityProcessor()

        assertNull(processor.location)
        assertEquals(SensorManager.GRAVITY_EARTH.toDouble(), processor.expectedGravityNorm, 0.0)
    }

    @Test
    fun expectedGravityNorm_whenLocation_returnsExpectedValue() {
        val location = getLocation()
        val processor = AccelerometerGravityProcessor(location = location)

        assertSame(location, processor.location)

        val expectedNorm =
            NEDGravityEstimator.estimateGravityAndReturnNew(location.toNEDPosition()).norm
        assertEquals(expectedNorm, processor.expectedGravityNorm, 0.0)
    }

    private fun getLocation(): Location {
        val randomizer = UniformRandomizer()
        val latitudeDegrees = randomizer.nextDouble(MIN_LATITUDE_DEGREES, MAX_LATITUDE_DEGREES)
        val longitudeDegrees = randomizer.nextDouble(MIN_LONGITUDE_DEGREES, MAX_LONGITUDE_DEGREES)
        val height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT)

        every { location.latitude }.returns(latitudeDegrees)
        every { location.longitude }.returns(longitudeDegrees)
        every { location.altitude }.returns(height)

        return location
    }

    private companion object {
        const val TIME_INTERVAL_NANOS = 20_000_000

        const val MIN_LATITUDE_DEGREES = -90.0
        const val MAX_LATITUDE_DEGREES = 90.0

        const val MIN_LONGITUDE_DEGREES = -180.0
        const val MAX_LONGITUDE_DEGREES = 180.0

        const val MIN_HEIGHT = -100.0
        const val MAX_HEIGHT = 4000.0

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }

    @Test
    fun process_whenFreeFall_doesNotProduceNaNAndReturnsFalse() {
        val processor = AccelerometerGravityProcessor(adjustGravityNorm = true)
        val rest = AccelerometerSensorMeasurement(0.0f, 0.0f, 9.81f, timestamp = 0L)
        val rest2 = AccelerometerSensorMeasurement(0.0f, 0.0f, 9.81f, timestamp = 10_000_000L)
        assertFalse(processor.process(rest))
        assertTrue(processor.process(rest2))
        val gz = processor.gz

        val freeFall = AccelerometerSensorMeasurement(0.0f, 0.0f, 0.0f, timestamp = 20_000_000L)
        val noisy = AccelerometerSensorMeasurement(1e-6f, 0.0f, 0.0f, timestamp = 40_000_000L)

        // with a long time constant the filtered value stays large: force a tiny tau
        processor.tau = 1e-6
        assertFalse(processor.process(freeFall))
        assertFalse(processor.process(noisy))
        assertFalse(processor.gx.isNaN())
        assertFalse(processor.gy.isNaN())
        assertFalse(processor.gz.isNaN())
        assertEquals(gz, processor.gz, 0.0)
    }

    @Test
    fun process_whenFirstSample_startsFromSampleInsteadOfZero() {
        val processor = AccelerometerGravityProcessor(adjustGravityNorm = false)

        val measurement = AccelerometerSensorMeasurement(1.0f, 2.0f, 9.0f, timestamp = 1_000L)
        // first sample only initialises the filter
        assertFalse(processor.process(measurement))

        // a second identical sample returns the first sample, not a value blended with zero
        assertTrue(
            processor.process(AccelerometerSensorMeasurement(1.0f, 2.0f, 9.0f, timestamp = 20_001_000L))
        )

        // ENU to NED: (x, y, z) -> (y, x, -z)
        assertEquals(2.0, processor.gx, 1e-6)
        assertEquals(1.0, processor.gy, 1e-6)
        assertEquals(-9.0, processor.gz, 1e-6)
    }

    @Test
    fun reset_clearsLowPassState() {
        val processor = AccelerometerGravityProcessor(adjustGravityNorm = false)

        assertFalse(processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 10.0f, timestamp = 0L)))
        assertTrue(
            processor.process(
                AccelerometerSensorMeasurement(0.0f, 0.0f, 10.0f, timestamp = 20_000_000L)
            )
        )

        processor.reset()

        // after reset the filter restarts from the first sample, not from the old state
        assertFalse(
            processor.process(
                AccelerometerSensorMeasurement(0.0f, 0.0f, 5.0f, timestamp = 1_000_000_000L)
            )
        )
        assertTrue(
            processor.process(
                AccelerometerSensorMeasurement(0.0f, 0.0f, 5.0f, timestamp = 1_020_000_000L)
            )
        )
        assertEquals(-5.0, processor.gz, 1e-6)
    }

    @Test
    fun process_whenDifferentRates_outputIsRateIndependent() {
        val tau = 0.5
        val duration = 1.0
        val results = listOf(50, 500).map { rate ->
            val processor = AccelerometerGravityProcessor(adjustGravityNorm = false)
            processor.tau = tau
            val dtNanos = 1_000_000_000L / rate
            // start at rest then step to a different value
            processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 10.0f, timestamp = 0L))
            var t = 0L
            val steps = (duration * rate).toInt()
            for (i in 1..steps) {
                t += dtNanos
                processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 20.0f, timestamp = t))
            }
            processor.gz
        }

        val expected = -(20.0 - 10.0 * Math.exp(-duration / tau))
        assertEquals(expected, results[0], 1e-3)
        assertEquals(expected, results[1], 1e-3)
        assertEquals(results[0], results[1], 1e-3)
    }

    @Test
    fun tau_whenInvalid_throws() {
        val processor = AccelerometerGravityProcessor()

        assertEquals(0.5, processor.tau, 0.0)
        assertThrows(IllegalArgumentException::class.java) { processor.tau = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { processor.tau = -1.0 }
    }

    @Test
    fun accelerationGate_setsIsReliable() {
        val processor = AccelerometerGravityProcessor(adjustGravityNorm = false)

        assertEquals(0.1 * SensorManager.GRAVITY_EARTH, processor.accelerationGate, 1e-6)
        assertTrue(processor.isReliable)

        processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 9.81f, timestamp = 0L))
        processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 9.81f, timestamp = 10_000_000L))
        assertTrue(processor.isReliable)

        // linear acceleration of 3 m/s^2 along gravity exceeds gate
        processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 12.81f, timestamp = 20_000_000L))
        assertFalse(processor.isReliable)

        processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 9.9f, timestamp = 40_000_000L))
        assertTrue(processor.isReliable)

        processor.accelerationGate = 0.0
        processor.process(AccelerometerSensorMeasurement(0.0f, 0.0f, 9.9f, timestamp = 60_000_000L))
        assertFalse(processor.isReliable)

        assertThrows(IllegalArgumentException::class.java) { processor.accelerationGate = -1.0 }
    }

    @Test
    fun expectedGravityNorm_isCachedUntilLocationChanges() {
        val processor = AccelerometerGravityProcessor()
        val first = processor.expectedGravityNorm
        assertEquals(first, processor.expectedGravityNorm, 0.0)

        processor.location = getLocation()
        val withLocation = processor.expectedGravityNorm
        assertNotEquals(first, withLocation, 0.0)
        assertEquals(withLocation, processor.expectedGravityNorm, 0.0)

        processor.location = null
        assertEquals(first, processor.expectedGravityNorm, 0.0)
    }
}
