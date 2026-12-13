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
import android.os.Looper
import com.irurueta.android.navigation.inertial.collectors.interpolators.AccelerometerSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.interpolators.GyroscopeSensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.justRun
import io.mockk.mockk
import io.mockk.slot
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf
import java.util.Queue
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit

/**
 * Tests the synchronization logic of [SyncedSensorCollector] using synthetic events of a
 * 400 Hz gyroscope (primary sensor) and a 5 Hz accelerometer, whose values are a linear function
 * of time (ground truth) so that interpolation can be verified.
 */
@RunWith(RobolectricTestRunner::class)
class SyncedSensorCollectorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @MockK
    private lateinit var sensorManager: SensorManager

    @MockK
    private lateinit var accelerometerSensor: Sensor

    @MockK
    private lateinit var gyroscopeSensor: Sensor

    private val emissions = mutableListOf<Emission>()

    private val stalledChanges = mutableListOf<Pair<SensorType, Boolean>>()

    @Before
    fun setUp() {
        every { accelerometerSensor.type }.returns(ACCELEROMETER_TYPE)
        every { gyroscopeSensor.type }.returns(GYROSCOPE_TYPE)
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every {
            sensorManager.registerListener(any(), any<Sensor>(), any(), any<Handler>())
        }.returns(true)
        justRun { sensorManager.unregisterListener(any(), any<Sensor>()) }
        justRun { sensorManager.unregisterListener(any<SensorEventListener>()) }
    }

    @Test
    fun constructor_setsDefaultValues() {
        val collector = createCollector()

        assertEquals(SyncPolicy.HOLD_LAST, collector.syncPolicy)
        assertEquals(WINDOW, collector.maxEmissionDelayNanoseconds)
        assertEquals(1_000_000_000L, collector.stalledSensorTimeoutNanoseconds)
        assertNull(collector.stalledSensorListener)
        assertNull(collector.listenerHandler)
        assertFalse(collector.running)
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.numberOfDiscardedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
    }

    @Test
    fun policyOptions_whenRunning_throwIllegalStateException() {
        val collector = createCollector()
        assertTrue(collector.start())
        try {
            try {
                collector.syncPolicy = SyncPolicy.DELAY_AND_INTERPOLATE
                fail("IllegalStateException expected but not thrown")
            } catch (_: IllegalStateException) {
                // expected
            }
            try {
                collector.maxEmissionDelayNanoseconds = 1L
                fail("IllegalStateException expected but not thrown")
            } catch (_: IllegalStateException) {
                // expected
            }
            assertEquals(SyncPolicy.HOLD_LAST, collector.syncPolicy)
            assertEquals(WINDOW, collector.maxEmissionDelayNanoseconds)
        } finally {
            collector.stop()
        }

        // can be changed once stopped
        collector.syncPolicy = SyncPolicy.DELAY_AND_INTERPOLATE
        collector.maxEmissionDelayNanoseconds = 5L
        assertEquals(SyncPolicy.DELAY_AND_INTERPOLATE, collector.syncPolicy)
        assertEquals(5L, collector.maxEmissionDelayNanoseconds)
    }

    @Test(expected = IllegalArgumentException::class)
    fun maxEmissionDelayNanoseconds_whenNegative_throwsIllegalArgumentException() {
        createCollector().maxEmissionDelayNanoseconds = -1L
    }

    @Test
    fun holdLast_whenGyroscope400HzAndAccelerometer5Hz_emitsEveryPrimaryEventWithGrowingAge() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        val gyroscopeTimestamps = feed(listener, 0L, 1_000L)

        // every primary event emits (accelerometer sample at t = 0 arrives before first gyro)
        assertEquals(gyroscopeTimestamps.size, emissions.size)
        assertEquals(400, emissions.size)
        assertEquals(gyroscopeTimestamps, emissions.map { it.timestamp })
        assertEquals(emissions.size.toLong(), collector.numberOfProcessedMeasurements)

        for (e in emissions) {
            val sinceLastAccelerometer = e.timestamp % ACCELEROMETER_PERIOD
            assertEquals(sinceLastAccelerometer, e.accelerometerAge)
            assertEquals(0L, e.gyroscopeAge)
            // accelerometer value is held from the last sample
            assertEquals(valueAt(e.timestamp - sinceLastAccelerometer), e.ax, TOLERANCE)
            assertEquals(valueAt(e.timestamp), e.wx, TOLERANCE)
        }
        // age grows within each accelerometer period
        assertTrue(emissions[1].accelerometerAge > emissions[0].accelerometerAge)
        assertTrue(emissions[10].accelerometerAge > emissions[5].accelerometerAge)
    }

    @Test
    fun holdLast_whenNoDataFromOtherSensor_doesNotEmitUntilAvailable() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(gyroscopeEvent(1_000_000L))
        assertTrue(emissions.isEmpty())
        assertEquals(0L, collector.numberOfProcessedMeasurements)

        listener.onSensorChanged(accelerometerEvent(1_500_000L))
        listener.onSensorChanged(gyroscopeEvent(2_000_000L))
        assertEquals(1, emissions.size)
        assertEquals(500_000L, emissions[0].accelerometerAge)
    }

    @Test
    fun holdLast_whenInterpolationDisabled_usesClosestSampleAndExposesAge() {
        val collector = createCollector(interpolationEnabled = false)
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        listener.onSensorChanged(accelerometerEvent(ACCELEROMETER_PERIOD))
        listener.onSensorChanged(gyroscopeEvent(ACCELEROMETER_PERIOD + 1_000_000L))

        assertEquals(1, emissions.size)
        assertEquals(valueAt(ACCELEROMETER_PERIOD), emissions[0].ax, TOLERANCE)
        assertEquals(1_000_000L, emissions[0].accelerometerAge)
    }

    @Test
    fun delayAndInterpolate_whenGyroscope400HzAndAccelerometer5Hz_interpolatesWithZeroAge() {
        val collector = createCollector()
        collector.syncPolicy = SyncPolicy.DELAY_AND_INTERPOLATE
        val listener = eventListenerOf(collector)

        val gyroscopeTimestamps = feed(listener, 0L, 1_000L)

        // no primary event is dropped, emitted in order. Last pending ones are still waiting
        assertTrue(emissions.size > 390)
        assertEquals(gyroscopeTimestamps.take(emissions.size), emissions.map { it.timestamp })
        for (e in emissions) {
            // values match linear ground truth
            assertEquals(valueAt(e.timestamp), e.ax, TOLERANCE)
            assertEquals(valueAt(e.timestamp), e.wx, TOLERANCE)
            assertEquals(0L, e.accelerometerAge)
            assertEquals(0L, e.gyroscopeAge)
            // emission is delayed by at most the bound
            assertTrue(e.delay <= collector.maxEmissionDelayNanoseconds)
        }
        // and delayed until the next accelerometer sample is available
        assertTrue(emissions.any { it.delay > 100_000_000L })
        assertEquals(emissions.size.toLong(), collector.numberOfProcessedMeasurements)
    }

    @Test
    fun delayAndInterpolate_whenSecondarySensorStops_fallsBackToHoldWithoutDropping() {
        val collector = createCollector()
        collector.syncPolicy = SyncPolicy.DELAY_AND_INTERPOLATE
        collector.maxEmissionDelayNanoseconds = 50_000_000L
        val listener = eventListenerOf(collector)

        // accelerometer stops after t = 400 ms
        val gyroscopeTimestamps = feed(
            listener,
            0L,
            1_000L,
            accelerometerUntil = 400L
        )

        // nothing is dropped, in order, only the ones still waiting for the bound are pending
        assertEquals(gyroscopeTimestamps.take(emissions.size), emissions.map { it.timestamp })
        val lastGyroscope = gyroscopeTimestamps.last()
        val expected = gyroscopeTimestamps.count {
            lastGyroscope - it >= collector.maxEmissionDelayNanoseconds
        }
        assertEquals(expected, emissions.size)

        // the bound forces emission with held samples (age reflects it) unless a later sample
        // arrived meanwhile, in which case it is interpolated
        for (e in emissions) {
            assertEquals(valueAt(e.timestamp - e.accelerometerAge), e.ax, TOLERANCE)
            assertTrue(e.delay <= collector.maxEmissionDelayNanoseconds)
            if (e.timestamp > 400L * MS) {
                assertEquals(e.timestamp - 400L * MS, e.accelerometerAge)
            }
        }
        assertTrue(emissions.any { it.timestamp > 400L * MS && it.accelerometerAge > 0L })
    }

    @Test
    fun delayAndInterpolate_whenPendingRingOverflowsOrEventsOutOfOrder_neverDropsAndKeepsOrder() {
        val collector = createCollector(windowNanoseconds = 10_000_000_000_000L)
        collector.syncPolicy = SyncPolicy.DELAY_AND_INTERPOLATE
        collector.maxEmissionDelayNanoseconds = 10_000_000_000_000L
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        val total = 1_100
        for (i in 1..total) {
            listener.onSensorChanged(gyroscopeEvent(i * GYROSCOPE_PERIOD))
        }
        // an out of order primary sample is inserted in order
        listener.onSensorChanged(gyroscopeEvent(1_000L * GYROSCOPE_PERIOD + GYROSCOPE_PERIOD / 2))

        // ring capacity is 1024, so the oldest ones were forced out in order
        assertEquals(total + 1 - 1024, emissions.size)
        assertEquals(emissions.map { it.timestamp }.sorted(), emissions.map { it.timestamp })
        assertEquals(GYROSCOPE_PERIOD, emissions.first().timestamp)

        // every other sensor having a later sample flushes the rest in order
        listener.onSensorChanged(accelerometerEvent((total + 1) * GYROSCOPE_PERIOD))
        assertEquals(total + 1, emissions.size)
        assertEquals(emissions.map { it.timestamp }.sorted(), emissions.map { it.timestamp })
        assertTrue(emissions.map { it.timestamp }.contains(1_000L * GYROSCOPE_PERIOD + GYROSCOPE_PERIOD / 2))
    }

    @Test
    fun stalledSensor_whenSensorStopsAndRecovers_notifiesOnlyTransitions() {
        val collector = createCollector()
        collector.stalledSensorTimeoutNanoseconds = 300_000_000L
        collector.stalledSensorListener =
            SyncedSensorCollector.OnSensorStalledListener { c, sensorType, stalled ->
                assertSame(collector, c)
                stalledChanges.add(Pair(sensorType, stalled))
            }
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        var timestamp = 0L
        while (timestamp <= 1_000L * MS) {
            timestamp += GYROSCOPE_PERIOD
            listener.onSensorChanged(gyroscopeEvent(timestamp))
        }

        // accelerometer became stalled exactly once
        assertEquals(listOf(Pair(SensorType.ACCELEROMETER_UNCALIBRATED, true)), stalledChanges)

        // recovers on next sample, once
        listener.onSensorChanged(accelerometerEvent(timestamp))
        listener.onSensorChanged(gyroscopeEvent(timestamp + GYROSCOPE_PERIOD))
        assertEquals(
            listOf(
                Pair(SensorType.ACCELEROMETER_UNCALIBRATED, true),
                Pair(SensorType.ACCELEROMETER_UNCALIBRATED, false)
            ), stalledChanges
        )

        // primary sensor can also stall when the other one keeps delivering
        stalledChanges.clear()
        var accelerometerTimestamp = timestamp
        while (accelerometerTimestamp <= timestamp + 400L * MS) {
            accelerometerTimestamp += ACCELEROMETER_PERIOD / 10
            listener.onSensorChanged(accelerometerEvent(accelerometerTimestamp))
        }
        assertEquals(listOf(Pair(SensorType.GYROSCOPE_UNCALIBRATED, true)), stalledChanges)
    }

    @Test
    fun stalledSensor_whenSensorNeverDelivers_isReportedAfterTimeout() {
        val collector = createCollector()
        collector.stalledSensorTimeoutNanoseconds = 100_000_000L
        collector.stalledSensorListener =
            SyncedSensorCollector.OnSensorStalledListener { _, sensorType, stalled ->
                stalledChanges.add(Pair(sensorType, stalled))
            }
        val listener = eventListenerOf(collector)
        assertTrue(collector.start())
        try {
            var timestamp = 1_000_000_000L
            for (i in 0 until 100) {
                timestamp += GYROSCOPE_PERIOD
                listener.onSensorChanged(gyroscopeEvent(timestamp))
            }
            assertEquals(listOf(Pair(SensorType.ACCELEROMETER_UNCALIBRATED, true)), stalledChanges)
        } finally {
            collector.stop()
        }
    }

    @Test
    fun stop_whenStalledSensors_clearsFlagsWithoutNotifyingAndAllowsNewTransitions() {
        val collector = createCollector()
        collector.stalledSensorTimeoutNanoseconds = 100_000_000L
        collector.stalledSensorListener =
            SyncedSensorCollector.OnSensorStalledListener { _, sensorType, stalled ->
                stalledChanges.add(Pair(sensorType, stalled))
            }
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        var timestamp = 0L
        repeat(100) {
            timestamp += GYROSCOPE_PERIOD
            listener.onSensorChanged(gyroscopeEvent(timestamp))
        }
        assertEquals(1, stalledChanges.size)

        collector.stop()
        assertEquals(1, stalledChanges.size)

        // same situation after restart produces a new transition
        assertTrue(collector.start())
        try {
            listener.onSensorChanged(accelerometerEvent(0L))
            timestamp = 0L
            repeat(100) {
                timestamp += GYROSCOPE_PERIOD
                listener.onSensorChanged(gyroscopeEvent(timestamp))
            }
            assertEquals(2, stalledChanges.size)
            assertTrue(stalledChanges.all { it.second })
        } finally {
            collector.stop()
        }
    }

    @Test
    fun onSensorChanged_whenStopped_ignoresEventsUntilStartedAgain() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        assertTrue(collector.start())
        listener.onSensorChanged(accelerometerEvent(1L * MS))
        listener.onSensorChanged(gyroscopeEvent(2L * MS))
        assertEquals(1, emissions.size)
        collector.stop()
        emissions.clear()

        // events still in flight after stop are ignored
        listener.onSensorChanged(accelerometerEvent(3L * MS))
        listener.onSensorChanged(gyroscopeEvent(4L * MS))

        assertTrue(emissions.isEmpty())
        assertTrue(collector.bufferOf(ACCELEROMETER_TYPE).isEmpty())
        assertTrue(collector.bufferOf(GYROSCOPE_TYPE).isEmpty())
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)

        // and accepted again once restarted
        assertTrue(collector.start())
        try {
            listener.onSensorChanged(accelerometerEvent(5L * MS))
            listener.onSensorChanged(gyroscopeEvent(6L * MS))
            assertEquals(1, emissions.size)
        } finally {
            collector.stop()
        }
    }

    @Test
    fun onSensorChanged_whenDeliveredOnThreadOfPreviousRun_ignoresEvent() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)
        val handlerSlot = slot<Handler>()
        every {
            sensorManager.registerListener(any(), gyroscopeSensor, any(), capture(handlerSlot))
        }.returns(true)

        assertTrue(collector.start())
        val previousHandler = handlerSlot.captured
        val release = CountDownLatch(1)
        val delivered = CountDownLatch(1)
        val accelerometerEvent = accelerometerEvent(1L * MS)
        val gyroscopeEvent = gyroscopeEvent(2L * MS)
        // an event of the first run that is delivered late, once the collector was restarted
        previousHandler.post {
            release.await(5, TimeUnit.SECONDS)
            listener.onSensorChanged(accelerometerEvent)
            listener.onSensorChanged(gyroscopeEvent)
            delivered.countDown()
        }

        collector.stop()
        assertTrue(collector.start())
        try {
            assertNotSame(previousHandler, handlerSlot.captured)
            release.countDown()
            assertTrue(delivered.await(5, TimeUnit.SECONDS))

            assertTrue(emissions.isEmpty())
            assertTrue(collector.bufferOf(ACCELEROMETER_TYPE).isEmpty())
            assertTrue(collector.bufferOf(GYROSCOPE_TYPE).isEmpty())
            assertEquals(0L, collector.numberOfProcessedMeasurements)
        } finally {
            collector.stop()
        }
    }

    @Test
    fun onSensorChanged_whenLateSampleNewerThanHeldOne_keepsItInsteadOfDiscarding() {
        val collector = createCollector(windowNanoseconds = 100L * MS)
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(100L * MS))
        listener.onSensorChanged(gyroscopeEvent(1_000L * MS))
        // more than one window behind the gyroscope, but newer than the held accelerometer sample
        listener.onSensorChanged(accelerometerEvent(500L * MS))

        assertEquals(0L, collector.numberOfDiscardedMeasurements)
        listener.onSensorChanged(gyroscopeEvent(1_001L * MS))
        val last = emissions.last()
        assertEquals(valueAt(500L * MS), last.ax, TOLERANCE)
        assertEquals(501L * MS, last.accelerometerAge)

        // a sample older than the window and than the held one is still discarded
        listener.onSensorChanged(accelerometerEvent(400L * MS))
        assertEquals(1L, collector.numberOfDiscardedMeasurements)
    }

    @Test
    fun holdLast_whenOnlyLaterSampleOfOtherSensor_exposesNegativeAge() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(gyroscopeEvent(1_000L * MS))
        assertTrue(emissions.isEmpty())
        listener.onSensorChanged(accelerometerEvent(1_050L * MS))
        // out of order primary sample, earlier than the only accelerometer sample
        listener.onSensorChanged(gyroscopeEvent(1_040L * MS))

        assertEquals(1, emissions.size)
        assertEquals(1_040L * MS, emissions[0].timestamp)
        assertEquals(-10L * MS, emissions[0].accelerometerAge)
    }

    @Test(expected = IllegalArgumentException::class)
    fun maxEmissionDelayNanoseconds_whenGreaterThanWindow_throwsIllegalArgumentException() {
        createCollector().maxEmissionDelayNanoseconds = WINDOW + 1L
    }

    @Test
    fun onAccuracyChanged_whenListenerHandlerSet_notifiesOnHandler() {
        val collector = createCollector()
        collector.listenerHandler = Handler(Looper.getMainLooper())
        val accuracies = mutableListOf<SensorType>()
        collector.accuracyChangedListener =
            SyncedSensorCollector.OnAccuracyChangedListener { _, sensorType, _ ->
                accuracies.add(sensorType)
            }
        val listener = eventListenerOf(collector)

        listener.onAccuracyChanged(accelerometerSensor, SensorManager.SENSOR_STATUS_ACCURACY_HIGH)

        // nothing is notified until the handler runs
        assertTrue(accuracies.isEmpty())
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(listOf(SensorType.ACCELEROMETER_UNCALIBRATED), accuracies)
    }

    @Test
    fun counters_whenEventsProcessed_updateProcessedAndMostRecentTimestamp() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(1_000L))
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(1_000L, collector.mostRecentTimestamp)

        listener.onSensorChanged(gyroscopeEvent(2_000L))
        listener.onSensorChanged(gyroscopeEvent(3_000L))
        assertEquals(2L, collector.numberOfProcessedMeasurements)
        assertEquals(3_000L, collector.mostRecentTimestamp)

        // an older (but inside the window) event does not decrease most recent timestamp
        listener.onSensorChanged(accelerometerEvent(2_500L))
        assertEquals(3_000L, collector.mostRecentTimestamp)
        assertEquals(2L, collector.numberOfProcessedMeasurements)

        collector.stop()
        assertEquals(0L, collector.numberOfProcessedMeasurements)
        assertEquals(0L, collector.mostRecentTimestamp)
        assertEquals(0L, collector.numberOfDiscardedMeasurements)
        assertFalse(collector.running)
    }

    @Test
    fun start_whenStaleBufferFromPreviousRun_doesNotProduceOldSamples() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        assertTrue(collector.start())
        listener.onSensorChanged(accelerometerEvent(1_000_000L))
        listener.onSensorChanged(gyroscopeEvent(1_100_000L))
        assertEquals(1, emissions.size)
        collector.stop()
        emissions.clear()

        // buffer was cleared on stop, as well as sample ages
        assertTrue(collector.bufferOf(ACCELEROMETER_TYPE).isEmpty())
        assertTrue(collector.bufferOf(GYROSCOPE_TYPE).isEmpty())
        assertEquals(
            SyncedSensorMeasurement.AGE_NOT_AVAILABLE,
            collector.currentMeasurement().sampleAgeNanoseconds(SensorType.ACCELEROMETER_UNCALIBRATED)
        )

        assertTrue(collector.start())
        try {
            // no accelerometer data in the new run, so nothing can be emitted with old data
            listener.onSensorChanged(gyroscopeEvent(2_000_000L))
            assertTrue(emissions.isEmpty())

            listener.onSensorChanged(accelerometerEvent(2_100_000L))
            listener.onSensorChanged(gyroscopeEvent(2_200_000L))
            assertEquals(1, emissions.size)
            assertEquals(valueAt(2_100_000L), emissions[0].ax, TOLERANCE)
            assertEquals(100_000L, emissions[0].accelerometerAge)
            assertEquals(1L, collector.numberOfProcessedMeasurements)
        } finally {
            collector.stop()
        }
    }

    @Test
    fun onSensorChanged_whenOutOfOrderAndDuplicateTimestamps_keepsOrderAndDiscardsOldOnes() {
        val collector = createCollector(windowNanoseconds = 100L * MS)
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(100L * MS))
        listener.onSensorChanged(accelerometerEvent(300L * MS))
        // out of order but inside the window
        listener.onSensorChanged(accelerometerEvent(250L * MS))
        // duplicate timestamp
        listener.onSensorChanged(accelerometerEvent(250L * MS))

        var queue = collector.bufferOf(ACCELEROMETER_TYPE)
        // first one is the newest at or before the window start (200 ms)
        assertEquals(
            listOf(100L * MS, 250L * MS, 250L * MS, 300L * MS),
            queue.map { it.timestamp }
        )
        assertEquals(0L, collector.numberOfDiscardedMeasurements)

        // older than the window (300 ms - 100 ms = 200 ms) is discarded and counted
        listener.onSensorChanged(accelerometerEvent(150L * MS))
        assertEquals(1L, collector.numberOfDiscardedMeasurements)
        queue = collector.bufferOf(ACCELEROMETER_TYPE)
        assertEquals(4, queue.size)
        assertEquals(300L * MS, collector.mostRecentTimestamp)

        // out of order primary samples are emitted too
        listener.onSensorChanged(gyroscopeEvent(290L * MS))
        listener.onSensorChanged(gyroscopeEvent(280L * MS))
        assertEquals(listOf(290L * MS, 280L * MS), emissions.map { it.timestamp })
    }

    @Test
    fun onSensorChanged_whenSensorHasNoDataYet_acceptsOldSampleInsteadOfLeavingQueueEmpty() {
        val collector = createCollector(windowNanoseconds = 100L * MS)
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(gyroscopeEvent(1_000L * MS))
        listener.onSensorChanged(accelerometerEvent(500L * MS))

        assertEquals(0L, collector.numberOfDiscardedMeasurements)
        assertEquals(1, collector.bufferOf(ACCELEROMETER_TYPE).size)
        listener.onSensorChanged(gyroscopeEvent(1_001L * MS))
        assertEquals(1, emissions.size)
        assertEquals(501L * MS, emissions[0].accelerometerAge)
    }

    @Test
    fun trim_keepsNewestSampleOfSlowSensorAndRecyclesOthers() {
        val collector = createCollector(windowNanoseconds = 100L * MS)
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        var timestamp = 0L
        repeat(400) {
            timestamp += GYROSCOPE_PERIOD
            listener.onSensorChanged(gyroscopeEvent(timestamp))
        }

        // slow sensor is never emptied
        val accelerometerQueue = collector.bufferOf(ACCELEROMETER_TYPE)
        assertEquals(1, accelerometerQueue.size)
        assertEquals(0L, accelerometerQueue.first().timestamp)
        // fast sensor only keeps window (+ newest sample before window start)
        val gyroscopeQueue = collector.bufferOf(GYROSCOPE_TYPE)
        assertTrue(gyroscopeQueue.size <= 100L * MS / GYROSCOPE_PERIOD + 2)
        assertTrue(gyroscopeQueue.first().timestamp <= timestamp - 100L * MS)
        assertEquals(timestamp, gyroscopeQueue.last().timestamp)
        assertEquals(400, emissions.size)
    }

    @Test
    fun onSensorChanged_whenUnsupportedOrNullEvent_doesNothing() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(null)

        val otherSensor = mockk<Sensor>()
        every { otherSensor.type }.returns(Sensor.TYPE_LIGHT)
        listener.onSensorChanged(createEvent(otherSensor, 1_000L, 1.0f))

        assertEquals(0L, collector.mostRecentTimestamp)
        assertTrue(emissions.isEmpty())
        assertTrue(collector.bufferOf(Sensor.TYPE_LIGHT).isEmpty())
    }

    @Test
    fun onSensorChanged_whenUpdateFails_recyclesInstanceAndIgnoresEvent() {
        val collector = createCollector()
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(1_000L))
        collector.failUpdates = true
        listener.onSensorChanged(accelerometerEvent(2_000L))
        listener.onSensorChanged(accelerometerEvent(3_000L))
        collector.failUpdates = false
        listener.onSensorChanged(accelerometerEvent(4_000L))

        assertEquals(4_000L, collector.mostRecentTimestamp)
        assertEquals(
            listOf(1_000L, 4_000L),
            collector.bufferOf(ACCELEROMETER_TYPE).map { it.timestamp }
        )
    }

    @Test
    fun start_whenRunning_returnsFalseWithoutRegisteringAgain() {
        val collector = createCollector()
        try {
            assertTrue(collector.start(123L))
            assertEquals(123L, collector.startTimestamp)
            assertFalse(collector.start(456L))
            assertEquals(123L, collector.startTimestamp)

            verify(exactly = 1) {
                sensorManager.registerListener(any(), accelerometerSensor, any(), any<Handler>())
            }
            verify(exactly = 1) {
                sensorManager.registerListener(any(), gyroscopeSensor, any(), any<Handler>())
            }
        } finally {
            collector.stop()
        }
    }

    @Test
    fun start_whenRegistrationFailsForOneSensor_unregistersAllAndIsNotRunning() {
        every {
            sensorManager.registerListener(any(), gyroscopeSensor, any(), any<Handler>())
        }.returns(false)
        val collector = createCollector()

        assertFalse(collector.start())

        assertFalse(collector.running)
        val accelerometerListener = slot<SensorEventListener>()
        verify(exactly = 1) {
            sensorManager.registerListener(
                capture(accelerometerListener),
                accelerometerSensor,
                any(),
                any<Handler>()
            )
        }
        // nothing remains registered
        verify(exactly = 1) {
            sensorManager.unregisterListener(accelerometerListener.captured, accelerometerSensor)
        }
        verify(exactly = 1) {
            sensorManager.unregisterListener(accelerometerListener.captured, gyroscopeSensor)
        }

        // can be started once registration works
        every {
            sensorManager.registerListener(any(), gyroscopeSensor, any(), any<Handler>())
        }.returns(true)
        try {
            assertTrue(collector.start())
        } finally {
            collector.stop()
        }
    }

    @Test
    fun startAndStop_whenSensorsOrSensorManagerNotAvailable_handleGracefully() {
        val withoutSensors = createCollector(sensorsAvailable = false)
        assertFalse(withoutSensors.start())
        assertFalse(withoutSensors.running)
        withoutSensors.stop()
        verify(exactly = 1) { sensorManager.unregisterListener(any<SensorEventListener>()) }

        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(null)
        val withoutManager = createCollector()
        assertFalse(withoutManager.start())
        assertFalse(withoutManager.running)
        withoutManager.stop()
    }

    @Test
    fun stop_whenCalledTwice_unregistersEachTime() {
        val collector = createCollector()
        assertTrue(collector.start())

        collector.stop()
        collector.stop()

        verify(exactly = 2) {
            sensorManager.unregisterListener(any(), accelerometerSensor)
        }
        verify(exactly = 2) {
            sensorManager.unregisterListener(any(), gyroscopeSensor)
        }
        assertFalse(collector.running)
    }

    @Test
    fun listeners_whenCollectorThreadDefault_areNotInvokedOnMainThread() {
        val collector = createCollector()
        val latch = CountDownLatch(1)
        val threads = mutableListOf<Thread>()
        collector.measurementListener = SyncedSensorCollector.OnMeasurementListener { _, _ ->
            threads.add(Thread.currentThread())
            latch.countDown()
        }
        val handlerSlot = slot<Handler>()
        val listenerSlot = slot<SensorEventListener>()
        every {
            sensorManager.registerListener(
                capture(listenerSlot),
                gyroscopeSensor,
                any(),
                capture(handlerSlot)
            )
        }.returns(true)

        assertTrue(collector.start())
        try {
            val handler = handlerSlot.captured
            val accelerometerEvent = accelerometerEvent(1_000L)
            val gyroscopeEvent = gyroscopeEvent(2_000L)
            handler.post {
                listenerSlot.captured.onSensorChanged(accelerometerEvent)
                listenerSlot.captured.onSensorChanged(gyroscopeEvent)
            }

            assertTrue(latch.await(5, TimeUnit.SECONDS))
            assertEquals(1, threads.size)
            assertNotSame(Looper.getMainLooper().thread, threads[0])
            assertNotSame(Thread.currentThread(), threads[0])
        } finally {
            collector.stop()
        }
    }

    @Test
    fun listeners_whenListenerHandlerSet_areInvokedOnHandlerWithCopies() {
        val collector = createCollector()
        collector.listenerHandler = Handler(Looper.getMainLooper())
        collector.stalledSensorTimeoutNanoseconds = 100_000_000L
        val notified = mutableListOf<AccelerometerAndGyroscopeSyncedSensorMeasurement>()
        val threads = mutableListOf<Thread>()
        collector.measurementListener = SyncedSensorCollector.OnMeasurementListener { _, m ->
            notified.add(m)
            threads.add(Thread.currentThread())
        }
        collector.stalledSensorListener =
            SyncedSensorCollector.OnSensorStalledListener { _, sensorType, stalled ->
                stalledChanges.add(Pair(sensorType, stalled))
                threads.add(Thread.currentThread())
            }
        val listener = eventListenerOf(collector)

        listener.onSensorChanged(accelerometerEvent(0L))
        var timestamp = 0L
        repeat(60) {
            timestamp += 5L * MS
            listener.onSensorChanged(gyroscopeEvent(timestamp))
        }

        // nothing is notified until the handler runs
        assertTrue(notified.isEmpty())
        assertTrue(stalledChanges.isEmpty())
        shadowOf(Looper.getMainLooper()).idle()

        assertEquals(60, notified.size)
        assertEquals(listOf(Pair(SensorType.ACCELEROMETER_UNCALIBRATED, true)), stalledChanges)
        assertTrue(threads.all { it === Thread.currentThread() })
        // copies are independent from the reused instance and from each other
        assertNotSame(notified[0], notified[1])
        assertEquals(5L * MS, notified[0].timestamp)
        assertEquals(10L * MS, notified[1].timestamp)
        assertEquals(valueAt(5L * MS), notified[0].gyroscopeMeasurement?.wx ?: -1.0f, TOLERANCE)
        assertEquals(valueAt(10L * MS), notified[1].gyroscopeMeasurement?.wx ?: -1.0f, TOLERANCE)
        assertNotEquals(
            notified[0].sampleAgeNanoseconds(SensorType.ACCELEROMETER_UNCALIBRATED),
            notified[59].sampleAgeNanoseconds(SensorType.ACCELEROMETER_UNCALIBRATED)
        )
    }

    @Test
    fun onAccuracyChanged_whenListener_notifies() {
        val collector = createCollector()
        val accuracies = mutableListOf<SensorType>()
        collector.accuracyChangedListener =
            SyncedSensorCollector.OnAccuracyChangedListener { _, sensorType, _ ->
                accuracies.add(sensorType)
            }
        val listener = eventListenerOf(collector)

        listener.onAccuracyChanged(null, SensorManager.SENSOR_STATUS_ACCURACY_HIGH)
        listener.onAccuracyChanged(accelerometerSensor, 1234)
        listener.onAccuracyChanged(accelerometerSensor, SensorManager.SENSOR_STATUS_ACCURACY_HIGH)

        assertEquals(listOf(SensorType.ACCELEROMETER_UNCALIBRATED), accuracies)
    }

    // -- helpers --

    private fun createCollector(
        windowNanoseconds: Long = WINDOW,
        interpolationEnabled: Boolean = true,
        sensorsAvailable: Boolean = true
    ): TestCollector {
        val collector = TestCollector(
            context,
            windowNanoseconds,
            interpolationEnabled,
            accelerometerSensor,
            gyroscopeSensor,
            sensorsAvailable
        )
        collector.measurementListener = SyncedSensorCollector.OnMeasurementListener { c, m ->
            emissions.add(
                Emission(
                    m.timestamp,
                    m.accelerometerMeasurement?.ax ?: Float.NaN,
                    m.gyroscopeMeasurement?.wx ?: Float.NaN,
                    m.sampleAgeNanoseconds(SensorType.ACCELEROMETER_UNCALIBRATED),
                    m.sampleAgeNanoseconds(SensorType.GYROSCOPE_UNCALIBRATED),
                    c.mostRecentTimestamp - m.timestamp
                )
            )
        }
        return collector
    }

    private fun eventListenerOf(collector: SyncedSensorCollector<*, *>): SensorEventListener {
        val field = SyncedSensorCollector::class.java.getDeclaredField("sensorEventListener")
        field.isAccessible = true
        return field.get(collector) as SensorEventListener
    }

    /**
     * Feeds 400 Hz gyroscope events and 5 Hz accelerometer events (sorted by timestamp, the
     * accelerometer first on ties) in the interval ]startMs, endMs], plus an accelerometer
     * sample at startMs.
     */
    private fun feed(
        listener: SensorEventListener,
        startMs: Long,
        endMs: Long,
        accelerometerUntil: Long = Long.MAX_VALUE
    ): List<Long> {
        val gyroscopeTimestamps = mutableListOf<Long>()
        var accelerometerTimestamp = startMs * MS
        var gyroscopeTimestamp = startMs * MS
        while (true) {
            val nextGyroscope = gyroscopeTimestamp
            val accelerometerActive =
                accelerometerTimestamp <= minOf(endMs, accelerometerUntil) * MS
            if (accelerometerActive && accelerometerTimestamp <= nextGyroscope) {
                listener.onSensorChanged(accelerometerEvent(accelerometerTimestamp))
                accelerometerTimestamp += ACCELEROMETER_PERIOD
                continue
            }
            if (nextGyroscope >= endMs * MS) {
                break
            }
            listener.onSensorChanged(gyroscopeEvent(nextGyroscope))
            gyroscopeTimestamps.add(nextGyroscope)
            gyroscopeTimestamp += GYROSCOPE_PERIOD
        }
        return gyroscopeTimestamps
    }

    private fun accelerometerEvent(timestamp: Long): SensorEvent {
        return createEvent(accelerometerSensor, timestamp, valueAt(timestamp))
    }

    private fun gyroscopeEvent(timestamp: Long): SensorEvent {
        return createEvent(gyroscopeSensor, timestamp, valueAt(timestamp))
    }

    private fun createEvent(sensor: Sensor, timestamp: Long, value: Float): SensorEvent {
        val constructor = SensorEvent::class.java.getDeclaredConstructor(Int::class.javaPrimitiveType)
        constructor.isAccessible = true
        val event = constructor.newInstance(3)
        event.sensor = sensor
        event.timestamp = timestamp
        event.values[0] = value
        return event
    }

    /**
     * Collected data of an emitted synced measurement.
     */
    private data class Emission(
        val timestamp: Long,
        val ax: Float,
        val wx: Float,
        val accelerometerAge: Long,
        val gyroscopeAge: Long,
        val delay: Long
    )

    /**
     * Collector using the template hooks to synchronize accelerometer and gyroscope.
     */
    private open class TestCollector(
        context: Context,
        windowNanoseconds: Long,
        interpolationEnabled: Boolean,
        private val accelerometerSensor: Sensor,
        private val gyroscopeSensor: Sensor,
        private val sensorsAvailableFlag: Boolean
    ) : SyncedSensorCollector<AccelerometerAndGyroscopeSyncedSensorMeasurement, TestCollector>(
        context,
        windowNanoseconds,
        interpolationEnabled
    ) {
        var failUpdates = false

        private val accelerometerMeasurement = AccelerometerSensorMeasurement()
        private val gyroscopeMeasurement = GyroscopeSensorMeasurement()
        private val accelerometerInterpolator = AccelerometerSensorMeasurementInterpolator()
        private val gyroscopeInterpolator = GyroscopeSensorMeasurementInterpolator()

        override val primarySensorType = GYROSCOPE_TYPE

        override val measurement = AccelerometerAndGyroscopeSyncedSensorMeasurement()

        override val sensors: Collection<Sensor>?
            get() = if (sensorsAvailableFlag) listOf(accelerometerSensor, gyroscopeSensor) else null

        override val sensorsAvailable: Boolean
            get() = sensorsAvailableFlag

        fun currentMeasurement() = measurement

        fun bufferOf(sensorType: Int): Queue<SensorMeasurement<*>> {
            return buffer[sensorType] ?: java.util.LinkedList()
        }

        override fun getSensorDelayFor(sensor: Sensor) = SensorDelay.FASTEST.value

        override fun newSensorMeasurement(sensorType: Int): SensorMeasurement<*>? {
            return when (sensorType) {
                ACCELEROMETER_TYPE -> AccelerometerSensorMeasurement()
                GYROSCOPE_TYPE -> GyroscopeSensorMeasurement()
                else -> null
            }
        }

        override fun updateSensorMeasurement(
            event: SensorEvent,
            measurement: SensorMeasurement<*>
        ): Boolean {
            if (failUpdates) {
                return false
            }
            measurement.timestamp = event.timestamp
            when (measurement) {
                is AccelerometerSensorMeasurement -> measurement.ax = event.values[0]
                is GyroscopeSensorMeasurement -> measurement.wx = event.values[0]
            }
            return true
        }

        @Suppress("UNCHECKED_CAST")
        override fun processSyncedSample(nowNanoSeconds: Long): Boolean {
            val accelerometerQueue = bufferOf(ACCELEROMETER_TYPE) as Queue<AccelerometerSensorMeasurement>
            val gyroscopeQueue = bufferOf(GYROSCOPE_TYPE) as Queue<GyroscopeSensorMeasurement>
            val hasAccelerometer = syncSample(
                SensorType.ACCELEROMETER_UNCALIBRATED,
                accelerometerQueue,
                accelerometerInterpolator,
                nowNanoSeconds,
                accelerometerMeasurement
            )
            val hasGyroscope = syncSample(
                SensorType.GYROSCOPE_UNCALIBRATED,
                gyroscopeQueue,
                gyroscopeInterpolator,
                nowNanoSeconds,
                gyroscopeMeasurement
            )
            if (!hasAccelerometer || !hasGyroscope) {
                return false
            }
            measurement.accelerometerMeasurement = accelerometerMeasurement
            measurement.gyroscopeMeasurement = gyroscopeMeasurement
            measurement.timestamp = nowNanoSeconds
            return true
        }
    }

    private companion object {
        const val MS = 1_000_000L
        const val WINDOW = 200_000_000L
        const val ACCELEROMETER_PERIOD = 200_000_000L
        const val GYROSCOPE_PERIOD = 2_500_000L
        const val TOLERANCE = 0.01f
        const val ACCELEROMETER_TYPE = Sensor.TYPE_ACCELEROMETER_UNCALIBRATED
        const val GYROSCOPE_TYPE = Sensor.TYPE_GYROSCOPE_UNCALIBRATED

        /**
         * Ground truth signal, linear in time: value in milliseconds.
         */
        fun valueAt(timestamp: Long): Float = timestamp.toFloat() / MS

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
