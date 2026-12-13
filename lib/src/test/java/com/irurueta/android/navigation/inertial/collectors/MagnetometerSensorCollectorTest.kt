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

package com.irurueta.android.navigation.inertial.collectors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.statistics.UniformRandomizer
import io.mockk.Called
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.justRun
import io.mockk.mockkStatic
import io.mockk.slot
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.*
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class MagnetometerSensorCollectorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var accuracyChangedListener:
            SensorCollector.OnAccuracyChangedListener<MagnetometerSensorMeasurement, MagnetometerSensorCollector>

    @MockK(relaxUnitFun = true)
    private lateinit var measurementListener:
            SensorCollector.OnMeasurementListener<MagnetometerSensorMeasurement, MagnetometerSensorCollector>

    @MockK
    private lateinit var sensor: Sensor

    @MockK
    private lateinit var event: SensorEvent

    @MockK
    private lateinit var context: Context

    @MockK
    private lateinit var sensorManager: SensorManager

    @Before
    fun setUp() {
        justRun { sensorManager.unregisterListener(any(), any<Sensor>()) }
        justRun { sensorManager.unregisterListener(any<SensorEventListener>()) }
    }

    @Test
    fun constructor_whenRequiredParameters_setsDefaultValues() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED.value) }.returns(
            sensor
        )

        val collector = MagnetometerSensorCollector(context)

        // check values
        assertSame(context, collector.context)
        assertEquals(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED, collector.sensorType)
        assertEquals(SensorDelay.FASTEST, collector.sensorDelay)
        assertNull(collector.accuracyChangedListener)
        assertNull(collector.measurementListener)
        assertSame(sensor, collector.sensor)
        assertTrue(collector.sensorAvailable)
        assertEquals(0L, collector.startTimestamp)
        assertFalse(collector.running)
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
    }

    @Test
    fun constructor_whenAllParameters_setsExpectedValues() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(MagnetometerSensorType.MAGNETOMETER.value) }.returns(
            sensor
        )

        val collector = MagnetometerSensorCollector(
            context,
            MagnetometerSensorType.MAGNETOMETER,
            SensorDelay.NORMAL,
            accuracyChangedListener,
            measurementListener
        )

        // check values
        assertSame(context, collector.context)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, collector.sensorType)
        assertEquals(SensorDelay.NORMAL, collector.sensorDelay)
        assertSame(accuracyChangedListener, collector.accuracyChangedListener)
        assertSame(measurementListener, collector.measurementListener)
        assertSame(sensor, collector.sensor)
        assertTrue(collector.sensorAvailable)
        assertEquals(0L, collector.startTimestamp)
        assertFalse(collector.running)
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
    }

    @Test
    fun accuracyChangedListener_setsExpectedValue() {
        val collector = MagnetometerSensorCollector(context)

        // check default value
        assertNull(collector.accuracyChangedListener)

        // set new value
        collector.accuracyChangedListener = accuracyChangedListener

        // check
        assertSame(accuracyChangedListener, collector.accuracyChangedListener)
    }

    @Test
    fun measurementListener_setsExpectedValue() {
        val collector = MagnetometerSensorCollector(context)

        // check default value
        assertNull(collector.measurementListener)

        // set new value
        collector.measurementListener = measurementListener

        // check
        assertSame(measurementListener, collector.measurementListener)
    }

    @Test
    fun sensor_whenSensorTypeMagnetometer_returnsExpectedValue() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD) }.returns(sensor)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector =
            MagnetometerSensorCollector(context, MagnetometerSensorType.MAGNETOMETER)

        assertSame(sensor, collector.sensor)
        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        verify(exactly = 1) { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD) }
    }

    @Test
    fun sensor_whenSensorTypeMagnetometerUncalibrated_returnsExpectedValue() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }.returns(sensor)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(
            context,
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        )

        assertSame(sensor, collector.sensor)
        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        verify(exactly = 1) { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
    }

    @Test
    fun sensorAvailable_whenSensorNotAvailable_returnsFalse() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
            .returns(null)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(context)

        assertFalse(collector.sensorAvailable)
        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        verify(exactly = 1) { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
    }

    @Test
    fun sensorAvailable_whenSensorTypeMagnetometer_returnsTrue() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD) }.returns(sensor)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector =
            MagnetometerSensorCollector(context, MagnetometerSensorType.MAGNETOMETER)

        assertTrue(collector.sensorAvailable)
        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        verify(exactly = 1) { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD) }
    }

    @Test
    fun sensorAvailable_whenSensorTypeMagnetometerUncalibrated_returnsTrue() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }.returns(sensor)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(
            context,
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED
        )

        assertTrue(collector.sensorAvailable)
        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        verify(exactly = 1) { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
    }

    @Test
    fun start_whenRunning_returnsFalse() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(System.nanoTime())

            val collector = MagnetometerSensorCollector(context)

            collector.setPrivateProperty("running", true)
            assertTrue(collector.running)

            assertFalse(collector.start())

            verify{context wasNot Called }
        }
    }

    @Test
    fun start_whenNoSensorManager_returnsFalse() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(System.nanoTime())

            every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(null)

            val collector = MagnetometerSensorCollector(context)
            assertEquals(0L, collector.startTimestamp)
            assertFalse(collector.start())

            verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }

            assertFalse(collector.running)
            assertEquals(0L, collector.startTimestamp)
        }
    }

    @Test
    fun start_whenNoSensor_returnsFalse() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(System.nanoTime())

            every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
                .returns(null)
            every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(true)
            every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

            val collector = MagnetometerSensorCollector(context)
            assertEquals(0L, collector.startTimestamp)
            assertFalse(collector.start())

            verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
            verify(exactly = 0) {
                sensorManager.registerListener(
                    any(),
                    any<Sensor>(),
                    collector.sensorDelay.value,
                    any<Handler>()
                )
            }

            assertFalse(collector.running)
            assertEquals(0L, collector.startTimestamp)
        }
    }

    @Test
    fun start_whenRegisterListenerFails_returnsFalse() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(System.nanoTime())

            every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
                .returns(sensor)
            every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(false)
            every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

            val collector = MagnetometerSensorCollector(context)
            assertEquals(0L, collector.startTimestamp)
            assertFalse(collector.start())

            verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
            val slot = slot<SensorEventListener>()
            verify(exactly = 1) {
                sensorManager.registerListener(
                    capture(slot),
                    sensor,
                    collector.sensorDelay.value,
                    any<Handler>()
                )
            }

            val eventListener = slot.captured

            val sensorEventListener: SensorEventListener? =
                getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
            requireNotNull(sensorEventListener)
            assertSame(sensorEventListener, eventListener)

            assertFalse(collector.running)
            assertNotEquals(0L, collector.startTimestamp)
        }
    }

    @Test
    fun start_whenRegisterListenerSucceeds_registersListener() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(System.nanoTime())

            every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
                .returns(sensor)
            every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(true)
            every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

            val collector = MagnetometerSensorCollector(context)
            assertEquals(0L, collector.startTimestamp)
            assertTrue(collector.start())

            verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
            val slot = slot<SensorEventListener>()
            verify(exactly = 1) {
                sensorManager.registerListener(
                    capture(slot),
                    sensor,
                    collector.sensorDelay.value,
                    any<Handler>()
                )
            }

            val eventListener = slot.captured

            val sensorEventListener: SensorEventListener? =
                getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
            requireNotNull(sensorEventListener)
            assertSame(sensorEventListener, eventListener)

            assertTrue(collector.running)
            assertNotEquals(0L, collector.startTimestamp)
        }
    }

    @Test
    fun start_whenStartTimestampProvided_registersListenerAndSetsStartTimestamp() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
            .returns(sensor)
        every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(true)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(context)
        assertEquals(0L, collector.startTimestamp)
        val startTimestamp = System.nanoTime()
        assertTrue(collector.start(startTimestamp))

        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        val slot = slot<SensorEventListener>()
        verify(exactly = 1) {
            sensorManager.registerListener(
                capture(slot),
                sensor,
                collector.sensorDelay.value,
                any<Handler>()
            )
        }

        val eventListener = slot.captured

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)
        assertSame(sensorEventListener, eventListener)

        assertTrue(collector.running)
        assertEquals(startTimestamp, collector.startTimestamp)
    }

    @Test
    fun stop_whenNoSensorManager_resetsParameters() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(null)

        val collector = MagnetometerSensorCollector(context)

        // set initial values
        val randomizer = UniformRandomizer()
        val startOffset1 = randomizer.nextLong()
        setPrivateProperty(SensorCollector::class, collector, "startOffset", startOffset1)

        val numberOfProcessedMeasurements = randomizer.nextLong()
        setPrivateProperty(
            SensorCollector::class,
            collector,
            "numberOfProcessedMeasurements",
            numberOfProcessedMeasurements
        )

        val mostRecentTimestamp = System.nanoTime()
        setPrivateProperty(
            SensorCollector::class,
            collector,
            "mostRecentTimestamp",
            mostRecentTimestamp
        )

        setPrivateProperty(SensorCollector::class, collector, "running", true)

        assertEquals(numberOfProcessedMeasurements, collector.numberOfProcessedMeasurements)
        assertEquals(mostRecentTimestamp, collector.mostRecentTimestamp)
        assertTrue(collector.running)

        collector.stop()

        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
        assertFalse(collector.running)
    }

    @Test
    fun stop_whenSensorManager_unregistersListenerAndResetsParameters() {
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
            .returns(sensor)
        justRun { sensorManager.unregisterListener(any(), any<Sensor>()) }
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(context)

        // set initial values
        val randomizer = UniformRandomizer()
        val startOffset1 = randomizer.nextLong()
        setPrivateProperty(SensorCollector::class, collector, "startOffset", startOffset1)

        val numberOfProcessedMeasurements = randomizer.nextLong()
        setPrivateProperty(
            SensorCollector::class,
            collector,
            "numberOfProcessedMeasurements",
            numberOfProcessedMeasurements
        )

        val mostRecentTimestamp = System.nanoTime()
        setPrivateProperty(
            SensorCollector::class,
            collector,
            "mostRecentTimestamp",
            mostRecentTimestamp
        )

        setPrivateProperty(SensorCollector::class, collector, "running", true)

        assertEquals(numberOfProcessedMeasurements, collector.numberOfProcessedMeasurements)
        assertEquals(mostRecentTimestamp, collector.mostRecentTimestamp)
        assertTrue(collector.running)

        collector.stop()

        // check that values have been reset
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
        assertFalse(collector.running)

        verify(exactly = 1) { context.getSystemService(Context.SENSOR_SERVICE) }
        val slot = slot<SensorEventListener>()
        verify(exactly = 1) { sensorManager.unregisterListener(capture(slot), sensor) }

        val eventListener = slot.captured

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)
        assertSame(sensorEventListener, eventListener)
    }

    @Test
    fun onSensorChanged_whenNoEvent_makesNoAction() {
        val collector =
            MagnetometerSensorCollector(context, measurementListener = measurementListener)

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        sensorEventListener.onSensorChanged(null)

        // check
        verify { measurementListener wasNot Called }

        assertEquals(0, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
    }

    @Test
    fun onSensorChanged_whenNoSensorType_makesNoAction() {
        every { sensor.type }.returns(Sensor.TYPE_GYROSCOPE)
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
            .returns(sensor)
        every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(true)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(
            context,
            measurementListener = measurementListener
        )

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        event.sensor = sensor
        sensorEventListener.onSensorChanged(event)

        // check
        verify { measurementListener wasNot Called }

        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
    }

    @Test
    fun onSensorChanged_whenValidSensor_notifiesMeasurement() {
        every { sensor.type }.returns(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED)
        every { sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) }
            .returns(sensor)
        every { sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>()) }.returns(true)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)

        val collector = MagnetometerSensorCollector(
            context,
            measurementListener = measurementListener
        )

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        // set start time
        val startTimestamp = System.nanoTime()
        setPrivateProperty(
            SensorCollector::class,
            collector,
            "startTimestamp",
            startTimestamp
        )

        event.sensor = sensor
        event.timestamp = System.nanoTime()
        event.accuracy = SensorManager.SENSOR_STATUS_ACCURACY_HIGH
        val valuesField = SensorEvent::class.java.getDeclaredField("values")
        valuesField.isAccessible = true
        valuesField.set(event, floatArrayOf(1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f))
        sensorEventListener.onSensorChanged(event)

        // check
        val slot = slot<MagnetometerSensorMeasurement>()
        verify(exactly = 1) { measurementListener.onMeasurement(collector, capture(slot)) }

        val measurement = slot.captured
        assertEquals(1.0f, measurement.bx, 0.0f)
        assertEquals(2.0f, measurement.by, 0.0f)
        assertEquals(3.0f, measurement.bz, 0.0f)
        assertEquals(4.0f, measurement.hardIronX)
        assertEquals(5.0f, measurement.hardIronY)
        assertEquals(6.0f, measurement.hardIronZ)
        assertEquals(event.timestamp, measurement.timestamp)
        assertEquals(SensorAccuracy.HIGH, measurement.accuracy)
        assertEquals(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED, measurement.sensorType)
        assertEquals(SensorCoordinateSystem.ENU, measurement.sensorCoordinateSystem)

        assertEquals(1, collector.numberOfProcessedMeasurements)
        assertEquals(measurement.timestamp, collector.mostRecentTimestamp)
    }

    @Test
    fun onAccuracyChanged_whenNoSensor_makesNoAction() {
        val collector = MagnetometerSensorCollector(
            context,
            accuracyChangedListener = accuracyChangedListener
        )

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        sensorEventListener.onAccuracyChanged(null, SensorAccuracy.HIGH.value)

        verify { accuracyChangedListener wasNot Called }
    }

    @Test
    fun onAccuracyChanged_whenUnsupportedSensorType_makesNoAction() {
        val collector = MagnetometerSensorCollector(
            context,
            accuracyChangedListener = accuracyChangedListener
        )

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        every { sensor.type }.returns(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED.value)
        sensorEventListener.onAccuracyChanged(sensor, SensorAccuracy.HIGH.value)

        verify { accuracyChangedListener wasNot Called }
    }

    @Test
    fun onAccuracyChanged_whenNoListener_executes() {
        val collector = MagnetometerSensorCollector(context)

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        every { sensor.type }.returns(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED.value)
        sensorEventListener.onAccuracyChanged(sensor, SensorAccuracy.HIGH.value)
    }

    @Test
    fun onAccuracyChanged_whenListener_notifies() {
        val collector = MagnetometerSensorCollector(
            context,
            accuracyChangedListener = accuracyChangedListener
        )

        val sensorEventListener: SensorEventListener? =
            getPrivateProperty(SensorCollector::class, collector, "sensorEventListener")
        requireNotNull(sensorEventListener)

        every { sensor.type }.returns(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED.value)
        sensorEventListener.onAccuracyChanged(sensor, SensorAccuracy.HIGH.value)

        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                collector,
                SensorAccuracy.HIGH
            )
        }
    }

    companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
