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


package com.irurueta.android.navigation.inertial.estimators.pose

import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference

/**
 * Several threads submit external measurements with random timing to a processor whose samples
 * come from a single consumer thread. Every measurement must end counted, be applied on the
 * consumer thread and be processed in timestamp order within each drain.
 */
class ExternalMeasurementConcurrencyTest {

    @Test
    fun submittedMeasurements_areAllAccountedFor() {
        for (seed in 1L..ITERATIONS) {
            runIteration(seed)
        }
    }

    @Test
    fun submittedMeasurements_withATinyQueue_dropTheOldestAndCountThem() {
        var dropped = 0L
        for (seed in 100L until 100L + ITERATIONS) {
            dropped += runIteration(seed, queueCapacity = 2).dropped
        }
        assertTrue(dropped > 0L)
    }

    @Test
    fun submittedMeasurements_whileTheConsumerWaits_areProcessedInTimestampOrder() {
        for (seed in 200L until 200L + ITERATIONS) {
            val outcome = runIteration(seed, queueCapacity = TOTAL, consumerWaits = true)
            assertEquals(0L, outcome.dropped)
            assertEquals(TOTAL.toLong(), outcome.delivered)
        }
    }

    private class Outcome(val dropped: Long, val delivered: Long)

    private fun runIteration(seed: Long, queueCapacity: Int = 16, consumerWaits: Boolean = false): Outcome {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
            externalSettings = ExternalMeasurementSettings(
                queueCapacity = queueCapacity,
                maxFutureSeconds = if (consumerWaits) 100.0 else 1.0
            )
        )
        val consumer = AtomicReference<Thread?>(null)
        val wrongThread = AtomicInteger()
        val outOfOrder = AtomicInteger()
        val notReachedYet = AtomicInteger()
        val delivered = AtomicInteger()
        val accepted = AtomicInteger()
        val sampleIndex = AtomicLong(-1L)
        val checkOrder = consumerWaits
        // consumer thread only
        var lastDrain = -1L
        var lastTimestamp = Long.MIN_VALUE
        var currentSampleTime = 0L

        processor.externalMeasurementListener =
            com.irurueta.android.navigation.inertial.processors.external
                .OnExternalMeasurementProcessedListener { result ->
                    if (Thread.currentThread() !== consumer.get()) {
                        wrongThread.incrementAndGet()
                    }
                    val drain = sampleIndex.get()
                    if (checkOrder && drain == lastDrain && result.timestampNs < lastTimestamp) {
                        outOfOrder.incrementAndGet()
                    }
                    if (result.timestampNs > currentSampleTime) {
                        notReachedYet.incrementAndGet()
                    }
                    lastDrain = drain
                    lastTimestamp = result.timestampNs
                    delivered.incrementAndGet()
                    if (result.status == MeasurementStatus.ACCEPTED) {
                        accepted.incrementAndGet()
                    }
                }
        processor.externalMeasurementUpdater =
            com.irurueta.android.navigation.inertial.processors.external
                .ExternalMeasurementUpdater { _, _, _, _ ->
                    if (Thread.currentThread() !== consumer.get()) {
                        wrongThread.incrementAndGet()
                    }
                    true
                }

        val firstSampleDone = CountDownLatch(1)
        val submittersDone = CountDownLatch(SUBMITTERS)
        val consumerDone = CountDownLatch(1)
        val failure = AtomicReference<Throwable?>(null)
        val submitted = AtomicLong()
        val rejectedAtSubmission = AtomicLong()

        val consumerThread = Thread {
            try {
                consumer.set(Thread.currentThread())
                val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
                val accelerometer = accelerometer()
                for (i in 0..SAMPLES) {
                    currentSampleTime = START + i * INTERVAL
                    sampleIndex.set(i.toLong())
                    processor.process(attitude, accelerometer, currentSampleTime)
                    if (i == 0) {
                        firstSampleDone.countDown()
                        if (consumerWaits) {
                            // nothing is submitted while samples are processed, so every drain
                            // sees a stable queue and its order is exactly the timestamp order
                            check(submittersDone.await(TIMEOUT_SECONDS, TimeUnit.SECONDS)) {
                                "submitters did not finish"
                            }
                        }
                    }
                }
                // wait for every submitter, then one more sample drains what is still queued
                check(submittersDone.await(TIMEOUT_SECONDS, TimeUnit.SECONDS)) {
                    "submitters did not finish"
                }
                currentSampleTime = START + (SAMPLES + 1) * INTERVAL
                sampleIndex.set(SAMPLES + 1L)
                processor.process(attitude, accelerometer, currentSampleTime)
            } catch (t: Throwable) {
                failure.compareAndSet(null, t)
                firstSampleDone.countDown()
            } finally {
                consumerDone.countDown()
            }
        }

        val submitterThreads = (0 until SUBMITTERS).map { id ->
            Thread {
                try {
                    check(firstSampleDone.await(TIMEOUT_SECONDS, TimeUnit.SECONDS)) {
                        "consumer did not start"
                    }
                    val random = Random(seed * 31 + id)
                    val covariance =
                        covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
                    val fix = PositionFixMeasurement()
                    val range = RangeMeasurement()
                    for (k in 0 until PER_SUBMITTER) {
                        // random busy delay, no sleeps
                        repeat(random.nextInt(40)) { Thread.yield() }
                        // inside the stream or a bit before its start, so that stale and (for a consumer
                        // that is behind the submitters) too-far-in-the-future ones also appear
                        val ts = START + (random.nextDouble() * (SAMPLES + 300) * INTERVAL).toLong() -
                                300 * INTERVAL
                        val ok = if (random.nextBoolean()) {
                            fix.set(ts, id, 0.0, 0.0, 0.0, covariance)
                            processor.enqueue(fix)
                        } else {
                            range.set(ts, id, 50.0, 0.1, 100.0, 0.0, 0.0)
                            processor.enqueue(range)
                        }
                        submitted.incrementAndGet()
                        if (!ok) {
                            rejectedAtSubmission.incrementAndGet()
                        }
                    }
                } catch (t: Throwable) {
                    failure.compareAndSet(null, t)
                } finally {
                    submittersDone.countDown()
                }
            }
        }

        consumerThread.start()
        submitterThreads.forEach { it.start() }
        assertTrue(consumerDone.await(TIMEOUT_SECONDS, TimeUnit.SECONDS))
        submitterThreads.forEach { it.join(TimeUnit.SECONDS.toMillis(TIMEOUT_SECONDS)) }
        consumerThread.join(TimeUnit.SECONDS.toMillis(TIMEOUT_SECONDS))
        assertNull(failure.get())

        val total = TOTAL.toLong()
        assertEquals(total, submitted.get())
        // nothing is held after the last drain: submitted = processed + rejected + dropped
        val processed = processor.externalProcessedCount
        val rejected = processor.externalStaleCount + processor.externalInvalidCount
        val dropped = processor.externalDroppedCount
        val held = 0L
        assertEquals(total, processed + rejected + dropped + held)
        // every measurement taken from the queue was reported exactly once: the rejections that
        // were not reported are those made at submission
        val reportedRejections = delivered.get().toLong() - accepted.get().toLong()
        val notReported = rejected - reportedRejections
        assertTrue(notReported >= 0L)
        // a submission returns false when it is rejected, or when the queue is full and the
        // measurement is older than everything stored (it is then one of the dropped ones)
        assertTrue(rejectedAtSubmission.get() >= notReported)
        assertTrue(rejectedAtSubmission.get() <= notReported + dropped)
        assertEquals(processed, accepted.get().toLong())
        assertEquals(0, wrongThread.get())
        assertEquals(0, outOfOrder.get())
        assertEquals(0, notReachedYet.get())
        return Outcome(dropped, delivered.get().toLong())
    }

    private fun accelerometer() = AccelerometerSensorMeasurement(
        ax = 0.0f,
        ay = 0.0f,
        az = LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.ENU
    )

    private companion object {
        const val ITERATIONS = 20L

        const val SUBMITTERS = 4

        const val PER_SUBMITTER = 300

        const val TOTAL = SUBMITTERS * PER_SUBMITTER

        const val SAMPLES = 2_000

        const val START = 1_000_000_000L

        const val INTERVAL = 2_000_000L

        const val TIMEOUT_SECONDS = 30L
    }
}
