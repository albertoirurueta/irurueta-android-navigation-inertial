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

import com.irurueta.algebra.Matrix
import android.content.Context
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetPrior
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.OnReinitialisationListener
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixCounts
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixProfileSettings
import com.irurueta.android.navigation.inertial.processors.pose.RecordingReinitialisationListener
import com.irurueta.android.navigation.inertial.processors.pose.RangeOffsetModel
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import java.lang.management.ManagementFactory
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.PI

@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorExternalMeasurementsTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun external_byDefault_isOff() {
        val estimator = LocalPoseEstimator(context)
        feed(estimator, 0, 10)

        assertNull(estimator.externalSettings)
        assertFalse(estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE))
        assertFalse(estimator.submitPositionFix(PositionFixMeasurement()))
        assertFalse(estimator.submitRange(timestamp(5), 1.0, 0.1, 0.0, 0.0))
        assertFalse(estimator.submitRange(RangeMeasurement()))
        assertEquals(0L, estimator.externalDroppedCount)
        assertEquals(0L, estimator.externalStaleCount)
        assertEquals(0L, estimator.externalInvalidCount)
        assertEquals(0L, estimator.externalProcessedCount)
    }

    @Test
    fun externalSettings_whenProvided_areExposedAndGivenToProcessor() {
        val settings = ExternalMeasurementSettings(queueCapacity = 4)
        val estimator = LocalPoseEstimator(context, externalSettings = settings)

        assertSame(settings, estimator.externalSettings)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        assertSame(settings, processor.externalSettings)
    }

    @Test
    fun mapFrameAndAlignment_areAppliedToTheProcessor() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val frame = MapFrame(yDown = true)
        estimator.mapFrame = frame
        estimator.mapAlignment = MapAlignment().set(10.0, 5.0, 1.0, PI / 2.0)

        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        assertSame(frame, estimator.mapFrame)
        assertSame(frame, processor.mapFrame)
        assertEquals(10.0, processor.mapAlignment.x, 0.0)
        assertEquals(PI / 2.0, estimator.mapAlignment.yawRad, 0.0)
        // reading gives a copy
        estimator.mapAlignment.x = 99.0
        assertEquals(10.0, estimator.mapAlignment.x, 0.0)
    }

    @Test
    fun getters_beforeFirstSample_giveTheOrigin() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        estimator.mapAlignment = MapAlignment().set(3.0, 4.0, 0.0, 0.0)
        val position = DoubleArray(3)
        val velocity = DoubleArray(3)

        estimator.getMapPosition(position)
        estimator.getMapVelocity(velocity)

        assertEquals(3.0, position[0], 1e-12)
        assertEquals(4.0, position[1], 1e-12)
        assertEquals(0.0, velocity[0], 1e-12)
        assertEquals(0.0, estimator.getMapHeading(), 1e-12)
        assertFalse(estimator.submitPositionFix(timestamp(0), 0.0, 0.0, COVARIANCE))
        assertEquals(1L, estimator.externalInvalidCount)
    }

    @Test
    fun submitPositionFix_forwardsItsProfile() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val profiles = ArrayList<Int>()
        estimator.externalMeasurementListener =
            OnExternalMeasurementProcessedListener { profiles.add(it.profile) }
        feed(estimator, 0, 10)

        assertTrue(
            estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE, 0.0, 1, profile = 2)
        )
        assertTrue(estimator.submitPositionFix(timestamp(6), 0.0, 0.0, COVARIANCE))
        feed(estimator, 10, 11)

        assertEquals(listOf(2, 0), profiles)
        assertThrows(IllegalArgumentException::class.java) {
            estimator.submitPositionFix(timestamp(7), 0.0, 0.0, COVARIANCE, profile = -1)
        }
    }

    @Test
    fun submit_afterSamples_isProcessedOnTheSensorThreadWithTheListener() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val callbackThreads = ArrayList<Thread>()
        val results = ArrayList<ExternalMeasurementResult>()
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            callbackThreads.add(Thread.currentThread())
            val copy = ExternalMeasurementResult()
            copy.copyFrom(it)
            results.add(copy)
        }
        var updated = 0
        estimator.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            updated++
            true
        }
        val sensorThread = Thread { feed(estimator, 0, 10) }
        sensorThread.start()
        sensorThread.join()

        val submitter = Thread {
            assertTrue(estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE, 0.0, 3))
            assertTrue(estimator.submitRange(timestamp(6), 2.0, 0.1, 2.0, 0.0, 0.0, null, 4))
            assertTrue(estimator.submitPositionFix(fixObject(timestamp(7))))
            assertTrue(estimator.submitRange(rangeObject(timestamp(8))))
        }
        submitter.start()
        submitter.join()
        // nothing is processed until the sensor thread produces a sample
        assertTrue(results.isEmpty())

        val secondSensorThread = Thread { feed(estimator, 10, 11) }
        secondSensorThread.start()
        secondSensorThread.join()

        assertEquals(4, results.size)
        assertTrue(callbackThreads.all { it === secondSensorThread })
        assertTrue(results.all { it.status == MeasurementStatus.ACCEPTED })
        assertEquals(3, results[0].sourceId)
        assertEquals(4, results[1].sourceId)
        assertEquals(4, updated)
        assertTrue(results.all { it.updateApplied })
        assertEquals(4L, estimator.externalProcessedCount)
        assertEquals(0L, estimator.externalInvalidCount)
    }

    @Test
    fun submit_whileAnotherThreadHoldsTheEstimatorLock_doesNotBlock() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        feed(estimator, 0, 10)
        val lock: Any = requireNotNull(estimator.getPrivateProperty("lock"))
        val held = CountDownLatch(1)
        val release = CountDownLatch(1)
        val holder = Thread {
            synchronized(lock) {
                held.countDown()
                release.await(10, TimeUnit.SECONDS)
            }
        }
        holder.start()
        assertTrue(held.await(5, TimeUnit.SECONDS))

        val accepted = AtomicBoolean(false)
        val submitter = Thread {
            accepted.set(
                estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE) &&
                        estimator.submitRange(timestamp(5), 1.0, 0.1, 1.0, 0.0)
            )
        }
        submitter.start()
        submitter.join(5000)
        val finished = !submitter.isAlive
        release.countDown()
        holder.join(5000)

        assertTrue(finished)
        assertTrue(accepted.get())
    }

    @Test
    fun submit_fromSeveralThreadsWhileSamplesAreProcessed_loosesNothing() {
        val settings = ExternalMeasurementSettings(queueCapacity = 64)
        val estimator = LocalPoseEstimator(context, externalSettings = settings)
        val callbackCount = AtomicInteger()
        val wrongThread = AtomicBoolean(false)
        feed(estimator, 0, 5)
        val sensorThreadRef = arrayOfNulls<Thread>(1)
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            callbackCount.incrementAndGet()
            if (Thread.currentThread() !== sensorThreadRef[0]) {
                wrongThread.set(true)
            }
        }
        val accepted = AtomicInteger()
        val start = CountDownLatch(1)
        val submitters = (0 until 4).map { id ->
            Thread {
                start.await()
                for (i in 0 until 200) {
                    // timestamps in the recent past of the samples being generated
                    if (estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE, 0.0, id)) {
                        accepted.incrementAndGet()
                    }
                }
            }
        }
        val sensor = Thread { feed(estimator, 5, 3000) }
        sensorThreadRef[0] = sensor
        submitters.forEach { it.start() }
        sensor.start()
        start.countDown()
        submitters.forEach { it.join(20000) }
        sensor.join(20000)
        // flush what is still queued
        val flush = Thread { feed(estimator, 3000, 3002) }
        sensorThreadRef[0] = flush
        flush.start()
        flush.join()

        assertFalse(wrongThread.get())
        assertEquals(
            accepted.get().toLong(),
            estimator.externalProcessedCount + estimator.externalStaleCount +
                    estimator.externalDroppedCount
        )
        assertEquals(
            estimator.externalProcessedCount + estimator.externalStaleCount,
            callbackCount.get().toLong()
        )
        assertEquals(0L, estimator.externalInvalidCount)
    }

    @Test
    fun positionCovarianceAndMargins_inMapFrame_areAvailable() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        estimator.estimatePositionCovariance = true
        feed(estimator, 0, 20)
        val covariance = PositionCovariance()
        val margins = DoubleArray(3)

        assertTrue(estimator.getPositionCovariance(covariance, PositionFrame.MAP))
        assertTrue(estimator.getPositionErrorMargins(margins, PositionFrame.MAP))

        assertEquals(PositionFrame.MAP, covariance.frame)
        assertTrue(margins.all { it > 0.0 })
    }

    @Test
    fun restart_clearsQueueAndCounters() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        feed(estimator, 0, 10)
        assertTrue(estimator.submitPositionFix(timestamp(20), 0.0, 0.0, COVARIANCE))
        assertFalse(estimator.submitPositionFix(timestamp(5), Double.NaN, 0.0, COVARIANCE))
        assertEquals(1L, estimator.externalInvalidCount)

        val method = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        method.isAccessible = true
        method.invoke(estimator)

        assertEquals(0L, estimator.externalInvalidCount)
        // not ready until the first sample of the new run
        assertFalse(estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE))
    }

    @Test
    fun fixGateCounters_byDefault_areZero() {
        val estimator = LocalPoseEstimator(context)

        assertEquals(0, estimator.appliedFixCount)
        assertEquals(0, estimator.rejectedFixCount)
        assertEquals(0, estimator.inflatedFixCount)
        assertEquals(0, estimator.skippedFixCount)
        assertEquals(0, estimator.reinitialisationCount)
    }

    @Test
    fun fixGateCounters_delegateToTheProcessor() {
        val estimator = LocalPoseEstimator(context)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        setCounter(processor, "appliedFixCount", 5)
        setCounter(processor, "rejectedFixCount", 1)
        setCounter(processor, "inflatedFixCount", 2)
        setCounter(processor, "skippedFixCount", 3)
        setCounter(processor, "reinitialisationCount", 4)

        assertEquals(5, estimator.appliedFixCount)
        assertEquals(1, estimator.rejectedFixCount)
        assertEquals(2, estimator.inflatedFixCount)
        assertEquals(3, estimator.skippedFixCount)
        assertEquals(4, estimator.reinitialisationCount)
    }

    @Test
    fun fixGateCounters_afterReset_areZero() {
        val estimator = LocalPoseEstimator(context)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        setCounter(processor, "appliedFixCount", 5)
        setCounter(processor, "rejectedFixCount", 1)
        setCounter(processor, "inflatedFixCount", 2)
        setCounter(processor, "skippedFixCount", 3)
        setCounter(processor, "reinitialisationCount", 4)

        val method = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        method.isAccessible = true
        method.invoke(estimator)

        assertEquals(0, estimator.appliedFixCount)
        assertEquals(0, estimator.rejectedFixCount)
        assertEquals(0, estimator.inflatedFixCount)
        assertEquals(0, estimator.skippedFixCount)
        assertEquals(0, estimator.reinitialisationCount)
    }

    @Test
    fun getPositionFixCounts_delegatesToTheProcessor() {
        val estimator = estimatorWithOneFixProfile()
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        setProfileCounter(processor, "appliedFixCountsOfProfiles", 1)
        setProfileCounter(processor, "skippedFixCountsOfProfiles", 2)
        setProfileCounter(processor, "rejectedFixCountsOfProfiles", 3)
        setProfileCounter(processor, "inflatedFixCountsOfProfiles", 4)
        setProfileCounter(processor, "reinitialisationCountsOfProfiles", 5)
        val result = PositionFixCounts()

        assertTrue(estimator.getPositionFixCounts(1, result))

        assertEquals(1, result.profile)
        assertEquals(1, result.applied)
        assertEquals(2, result.skipped)
        assertEquals(3, result.rejected)
        assertEquals(4, result.inflated)
        assertEquals(5, result.reinitialisations)
        assertFalse(estimator.getPositionFixCounts(2, result))
        assertFalse(estimator.getPositionFixCounts(-1, result))
        assertEquals(1, result.profile)
    }

    @Test
    fun getPositionFixCounts_readManyTimes_doesNotAllocate() {
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val estimator = estimatorWithOneFixProfile()
        val result = PositionFixCounts()
        var read = 0

        fun query() {
            for (i in 0 until 1000) {
                if (estimator.getPositionFixCounts(i % 2, result)) {
                    read += 1 + estimator.appliedFixCount
                }
            }
        }

        query()

        assertEquals(0L, minAllocatedBytes { query() })
        assertTrue(read > 0)
    }

    @Test
    fun rangeCounters_byDefault_areZero() {
        val estimator = LocalPoseEstimator(context)

        assertEquals(0, estimator.rejectedRangeCount)
        assertEquals(0, estimator.inflatedRangeCount)
        assertEquals(0, estimator.ignoredRangeCount)
        assertEquals(0, estimator.rangeReinitialisationCount)
    }

    @Test
    fun rangeCounters_delegateToTheProcessor() {
        val estimator = LocalPoseEstimator(context)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        setCounter(processor, "rejectedRangeCount", 1)
        setCounter(processor, "inflatedRangeCount", 2)
        setCounter(processor, "ignoredRangeCount", 3)
        setCounter(processor, "rangeReinitialisationCount", 4)

        assertEquals(1, estimator.rejectedRangeCount)
        assertEquals(2, estimator.inflatedRangeCount)
        assertEquals(3, estimator.ignoredRangeCount)
        assertEquals(4, estimator.rangeReinitialisationCount)
    }

    @Test
    fun rangeCounters_afterReset_areZero() {
        val estimator = LocalPoseEstimator(context)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        setCounter(processor, "rejectedRangeCount", 1)
        setCounter(processor, "inflatedRangeCount", 2)
        setCounter(processor, "ignoredRangeCount", 3)
        setCounter(processor, "rangeReinitialisationCount", 4)

        val method = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        method.isAccessible = true
        method.invoke(estimator)

        assertEquals(0, estimator.rejectedRangeCount)
        assertEquals(0, estimator.inflatedRangeCount)
        assertEquals(0, estimator.ignoredRangeCount)
        assertEquals(0, estimator.rangeReinitialisationCount)
    }

    @Test
    fun rangeOffsets_byDefault_areNotEstimated() {
        val estimator = LocalPoseEstimator(context)
        val prior = RangeOffsetPrior()
        prior.set(3, 1.0, 0.5)
        val estimate = RangeOffsetEstimate()

        assertFalse(estimator.setRangeOffsetPrior(prior))
        assertFalse(estimator.getRangeOffsetEstimate(3, estimate))
        assertFalse(estimate.active)
    }

    @Test
    fun rangeOffsets_withOffsetStates_storePriorsAndReportThemOnceAssigned() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(rangeOffsetModel = RangeOffsetModel.RANDOM_CONSTANT)
        )
        val prior = RangeOffsetPrior()
        prior.set(3, 1.0, 0.5)
        val estimate = RangeOffsetEstimate()

        assertTrue(estimator.setRangeOffsetPrior(prior))

        // no range has been applied, so the access point holds no slot yet
        assertFalse(estimator.getRangeOffsetEstimate(3, estimate))
        assertFalse(estimate.active)
    }

    @Test
    fun calibrationChange_keepsMapFrameAlignmentAndHooks() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val frame = MapFrame(yDown = true)
        estimator.mapFrame = frame
        estimator.mapAlignment = MapAlignment().set(1.0, 2.0, 0.0, 0.5)
        var notified = 0
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener { notified++ }
        val before: LocalPoseProcessor = requireNotNull(estimator.getPrivateProperty("poseProcessor"))

        val method = LocalPoseEstimator::class.java.getDeclaredMethod(
            "applyCalibration",
            com.irurueta.android.navigation.inertial.calibration.CalibrationResult::class.java
        )
        method.isAccessible = true
        method.invoke(estimator, null)

        val after: LocalPoseProcessor = requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        assertFalse(before === after)
        assertSame(frame, after.mapFrame)
        assertEquals(1.0, after.mapAlignment.x, 0.0)
        feed(estimator, 0, 10)
        assertTrue(estimator.submitPositionFix(timestamp(5), 1.0, 2.0, COVARIANCE))
        feed(estimator, 10, 11)
        assertEquals(1, notified)
    }

    @Test
    fun calibrationChange_keepsQueuedMeasurementsAndCounters() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        var notified = 0
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener { notified++ }
        feed(estimator, 0, 10)
        assertTrue(estimator.submitPositionFix(timestamp(5), 0.0, 0.0, COVARIANCE))
        feed(estimator, 10, 11)
        // newer than the last sample: held in the queue
        assertTrue(estimator.submitPositionFix(timestamp(13), 0.0, 0.0, COVARIANCE))
        assertEquals(1L, estimator.externalProcessedCount)

        val method = LocalPoseEstimator::class.java.getDeclaredMethod(
            "applyCalibration",
            com.irurueta.android.navigation.inertial.calibration.CalibrationResult::class.java
        )
        method.isAccessible = true
        method.invoke(estimator, null)

        // the new processor starts again and then reaches the held measurement
        feed(estimator, 11, 15)
        assertEquals(2, notified)
        assertEquals(2L, estimator.externalProcessedCount)
        assertEquals(0L, estimator.externalStaleCount)
    }

    @Test
    fun reinitialisationListener_isForwardedAndCanBeReplaced() {
        val estimator = LocalPoseEstimator(context)
        assertNull(estimator.reinitialisationListener)
        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        val forwarder = requireNotNull(processor.reinitialisationListener)
        // without a listener the events are ignored
        forwarder.onPositionReinitialised(1L, 2, 3, 4.0, 5.0, 6.0)
        forwarder.onRangeCovarianceReinitialised(7L, 8, 9.0)
        val events = mutableListOf<List<Any>>()
        val listener = object : OnReinitialisationListener {
            override fun onPositionReinitialised(
                timestampNs: Long,
                sourceId: Int,
                profile: Int,
                deltaNorthMeters: Double,
                deltaEastMeters: Double,
                deltaDownMeters: Double
            ) {
                events += listOf(
                    timestampNs, sourceId, profile, deltaNorthMeters, deltaEastMeters,
                    deltaDownMeters
                )
            }

            override fun onRangeCovarianceReinitialised(
                timestampNs: Long,
                sourceId: Int,
                positionStandardDeviationMeters: Double
            ) {
                events += listOf(timestampNs, sourceId, positionStandardDeviationMeters)
            }
        }

        estimator.reinitialisationListener = listener
        forwarder.onPositionReinitialised(1L, 2, 3, 4.0, 5.0, 6.0)
        forwarder.onRangeCovarianceReinitialised(7L, 8, 9.0)

        assertSame(listener, estimator.reinitialisationListener)
        assertEquals(listOf(listOf<Any>(1L, 2, 3, 4.0, 5.0, 6.0), listOf<Any>(7L, 8, 9.0)), events)
    }

    @Test
    fun reinitialisationListener_setAfterConstruction_receivesTheEventsOfTheProcessor() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(
                positionFixReinitialisationCount = 1,
                minPositionFixIntervalSeconds = 0.0
            ),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        val first = RecordingReinitialisationListener()
        val second = RecordingReinitialisationListener()
        feed(estimator, 0, 10)

        estimator.reinitialisationListener = first
        assertTrue(estimator.submitPositionFix(timestamp(9), FAR_FIX, 0.0, COVARIANCE))
        feed(estimator, 10, 11)
        estimator.reinitialisationListener = second
        assertTrue(estimator.submitPositionFix(timestamp(10), -FAR_FIX, 0.0, COVARIANCE))
        feed(estimator, 11, 12)

        assertEquals(2, estimator.reinitialisationCount)
        assertEquals(1, first.positions.size)
        assertEquals(timestamp(10), first.positions.single()[0].toLong())
        assertEquals(1, second.positions.size)
        assertEquals(timestamp(11), second.positions.single()[0].toLong())
        val position = DoubleArray(3)
        estimator.getMapPosition(position)
        assertEquals(-FAR_FIX, position[0], 0.5)
    }

    @Test
    fun reinitialisationListener_isKeptByThePoseProcessorRebuiltByACalibrationChange() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val listener = RecordingReinitialisationListener()
        estimator.reinitialisationListener = listener
        val method = LocalPoseEstimator::class.java.getDeclaredMethod(
            "applyCalibration",
            com.irurueta.android.navigation.inertial.calibration.CalibrationResult::class.java
        )
        method.isAccessible = true
        method.invoke(estimator, null)

        val processor: LocalPoseProcessor =
            requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        requireNotNull(processor.reinitialisationListener)
            .onRangeCovarianceReinitialised(7L, 8, 9.0)

        assertEquals(listOf(listOf<Number>(7L, 8, 9.0)), listener.ranges)
    }

    private fun setCounter(processor: LocalPoseProcessor, name: String, value: Int) {
        val field = LocalPoseProcessor::class.java.getDeclaredField(name)
        field.isAccessible = true
        field.setInt(processor, value)
    }

    private fun estimatorWithOneFixProfile() = LocalPoseEstimator(
        context,
        poseFilterSettings = PoseFilterSettings(
            positionFixProfiles = listOf(PositionFixProfileSettings())
        )
    )

    private fun setProfileCounter(processor: LocalPoseProcessor, name: String, value: Int) {
        val field = LocalPoseProcessor::class.java.getDeclaredField(name)
        field.isAccessible = true
        (field.get(processor) as IntArray)[1] = value
    }

    private fun fixObject(timestampNs: Long): PositionFixMeasurement {
        val fix = PositionFixMeasurement()
        fix.set(timestampNs, 1, 0.0, 0.0, 0.0, COVARIANCE)
        return fix
    }

    private fun rangeObject(timestampNs: Long): RangeMeasurement {
        val range = RangeMeasurement()
        range.set(timestampNs, 2, 3.0, 0.1, 3.0, 0.0, 0.0)
        return range
    }

    private fun feed(estimator: LocalPoseEstimator, from: Int, to: Int) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val listener = requireNotNull(collector.measurementListener)
        for (i in from until to) {
            listener.onMeasurement(collector, measurement(timestamp(i)))
        }
    }

    private fun measurement(timestamp: Long) =
        AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(
                Quaternion(1.0, 0.0, 0.0, 0.0),
                null,
                timestamp,
                SensorAccuracy.HIGH
            ),
            AccelerometerSensorMeasurement(
                0.0f, 0.0f, G,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, AccelerometerSensorType.ACCELEROMETER
            ),
            GyroscopeSensorMeasurement(
                0.0f, 0.0f, 0.0f,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, GyroscopeSensorType.GYROSCOPE
            ),
            timestamp
        )

    private fun timestamp(index: Int) = START_TIMESTAMP + index * INTERVAL_NANOS

    private companion object {
        const val G = 9.80665f

        const val START_TIMESTAMP = 1_000_000_000L

        const val INTERVAL_NANOS = 20_000_000L

        /** Map x coordinate of a fix far outside the gate, in metres. */
        const val FAR_FIX = 50.0

        val COVARIANCE: Matrix = Matrix.identity(3, 3).apply { multiplyByScalar(0.01) }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
