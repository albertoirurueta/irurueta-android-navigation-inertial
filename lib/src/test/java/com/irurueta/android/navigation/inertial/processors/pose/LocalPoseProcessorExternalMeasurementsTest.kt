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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition.HistoricCovarianceSource
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.PI

class LocalPoseProcessorExternalMeasurementsTest {

    @Test
    fun disabled_byDefault_isANoOp() {
        val processor = LocalPoseProcessor()
        feed(processor, 0, 10)

        assertEquals(null, processor.externalSettings)
        assertFalse(processor.enqueue(fix(timestamp(5), 0.0, 0.0)))
        assertFalse(processor.enqueue(range(timestamp(5), 1.0, 1.0, 0.0)))
        processor.processPendingMeasurements(timestamp(9))
        assertEquals(0L, processor.externalDroppedCount)
        assertEquals(0L, processor.externalStaleCount)
        assertEquals(0L, processor.externalInvalidCount)
        assertEquals(0L, processor.externalProcessedCount)
    }

    @Test
    fun poseTransformation_withAndWithoutExternalSettings_isIdentical() {
        val plain = LocalPoseProcessor(initialVelocity = NEDVelocity(1.0, 0.5, 0.0))
        val external = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.5, 0.0),
            externalSettings = ExternalMeasurementSettings()
        )
        feed(plain, 0, 50)
        feed(external, 0, 25)
        assertTrue(external.enqueue(fix(timestamp(20), 0.4, 0.2)))
        feed(external, 25, 50)

        assertEquals(
            plain.poseTransformation.translation.toList(),
            external.poseTransformation.translation.toList()
        )
        val plainRotation = plain.poseTransformation.rotation.toQuaternion()
        val externalRotation = external.poseTransformation.rotation.toQuaternion()
        assertEquals(plainRotation.a, externalRotation.a, 0.0)
        assertEquals(plainRotation.d, externalRotation.d, 0.0)
    }

    @Test
    fun enqueue_beforeFirstSample_isRejectedAndCounted() {
        val processor = movingProcessor()

        assertFalse(processor.enqueue(fix(timestamp(0), 0.0, 0.0)))
        assertFalse(processor.enqueue(range(timestamp(0), 1.0, 1.0, 0.0)))

        assertEquals(2L, processor.externalInvalidCount)
        assertEquals(0L, processor.externalProcessedCount)
    }

    @Test
    fun enqueue_invalidOrTooFarInTheFuture_isRejectedAndCounted() {
        val processor = movingProcessor()
        feed(processor, 0, 5)

        assertFalse(processor.enqueue(fix(timestamp(2), Double.NaN, 0.0)))
        assertFalse(processor.enqueue(range(timestamp(2), -1.0, 1.0, 0.0)))
        // more than the default 1 s after the last sample
        assertFalse(processor.enqueue(fix(timestamp(4) + 1_500_000_000L, 0.0, 0.0)))

        assertEquals(3L, processor.externalInvalidCount)
    }

    @Test
    fun fix_exactlyAtSampleTimestamp_hasInnovationAgainstThatSample() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 10)
        // at sample 5 (0.1 s) the true position is 0.1 m north
        assertTrue(processor.enqueue(fix(timestamp(5), 0.1 + 0.03, 0.0)))
        feed(processor, 10, 11)

        assertEquals(1, results.size)
        val result = results[0]
        assertEquals(MeasurementStatus.ACCEPTED, result.status)
        assertEquals(ExternalMeasurementKind.POSITION_FIX, result.kind)
        assertEquals(3, result.innovationSize)
        assertEquals(0.03, result.innovation[0], 1e-9)
        assertEquals(0.0, result.innovation[1], 1e-9)
        assertEquals(0.0, result.innovation[2], 1e-9)
        assertEquals(0.1, result.latencySeconds, 1e-9)
        assertEquals(1L, processor.externalProcessedCount)
    }

    @Test
    fun fix_betweenSamples_isInterpolatedAndUnbiasedByLatency() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 40)
        // fix taken half a sample after sample 15 (0.31 s) but delivered 0.4 s later
        val taken = timestamp(15) + INTERVAL / 2
        assertTrue(processor.enqueue(fix(taken, 0.31, 0.0)))
        feed(processor, 40, 41)

        val result = results.single()
        assertEquals(MeasurementStatus.ACCEPTED, result.status)
        assertEquals(0.0, result.innovation[0], 1e-9)
        // the naive innovation against the current position would be biased by v * latency
        val position = DoubleArray(3)
        processor.getNedDisplacement(position)
        val naive = 0.31 - position[0]
        assertEquals(-result.latencySeconds, naive, 0.011)
        assertTrue(result.latencySeconds > 0.39)
    }

    @Test
    fun fix_twoDimensional_hasTwoInnovationComponents() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 20)
        assertTrue(processor.enqueue(fix(timestamp(10), 0.2 + 0.01, 0.05, Double.NaN)))
        feed(processor, 20, 21)

        val result = results.single()
        assertEquals(2, result.innovationSize)
        assertEquals(0.01, result.innovation[0], 1e-9)
        // the map y axis points to the west when the alignment yaw is zero: y = -east
        assertEquals(-0.05, result.innovation[1], 1e-9)
    }

    @Test
    fun measurementInTheFuture_isHeldUntilASampleReachesIt() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 5)
        assertTrue(processor.enqueue(fix(timestamp(10), 0.2, 0.0)))
        feed(processor, 5, 10)

        assertTrue(results.isEmpty())
        feed(processor, 10, 11)
        assertEquals(1, results.size)
        assertEquals(0.0, results[0].innovation[0], 1e-9)
    }

    @Test
    fun measurementsSubmittedOutOfOrder_areProcessedInTimestampOrder() {
        val processor = movingProcessor()
        val timestamps = ArrayList<Long>()
        processor.externalMeasurementListener =
            com.irurueta.android.navigation.inertial.processors.external
                .OnExternalMeasurementProcessedListener { timestamps.add(it.timestampNs) }
        feed(processor, 0, 20)
        assertTrue(processor.enqueue(fix(timestamp(15), 0.3, 0.0)))
        assertTrue(processor.enqueue(fix(timestamp(5), 0.1, 0.0)))
        assertTrue(processor.enqueue(range(timestamp(10), 4.8, 0.1, 5.0)))
        feed(processor, 20, 21)

        assertEquals(listOf(timestamp(5), timestamp(10), timestamp(15)), timestamps)
    }

    @Test
    fun measurementOlderThanTheWindow_isRejectedAsStale() {
        val settings = ExternalMeasurementSettings(
            historyWindowSeconds = 0.2,
            historyMinIntervalSeconds = 0.02
        )
        val processor = movingProcessor(settings)
        val results = collect(processor)
        feed(processor, 0, 100)
        assertTrue(processor.enqueue(fix(timestamp(10), 0.2, 0.0)))
        feed(processor, 100, 101)

        assertEquals(MeasurementStatus.REJECTED_STALE, results.single().status)
        assertEquals(1L, processor.externalStaleCount)
        assertEquals(0L, processor.externalProcessedCount)
        assertTrue(results.single().normalisedInnovationSquared.isNaN())
    }

    @Test
    fun fullQueue_dropsTheOldestAndCountsIt() {
        val processor = movingProcessor(ExternalMeasurementSettings(queueCapacity = 2))
        feed(processor, 0, 10)
        assertTrue(processor.enqueue(fix(timestamp(20), 0.4, 0.0)))
        assertTrue(processor.enqueue(fix(timestamp(21), 0.4, 0.0)))
        assertTrue(processor.enqueue(fix(timestamp(22), 0.4, 0.0)))

        assertEquals(1L, processor.externalDroppedCount)
    }

    @Test
    fun updater_isCalledWithTheAlignedInnovationAndItsResultIsReported() {
        val processor = movingProcessor()
        processor.mapAlignment.set(1.0, 2.0, 0.0, 0.0)
        val results = collect(processor)
        var innovation = 0.0
        var stateNorth = 0.0
        var translationX = 0.0
        processor.externalMeasurementUpdater =
            com.irurueta.android.navigation.inertial.processors.external
                .ExternalMeasurementUpdater { delta, measurement, state, transform ->
                    innovation = delta[0]
                    stateNorth = state.position[0]
                    translationX = transform.translation[0]
                    assertEquals(timestamp(5), measurement.timestampNs)
                    true
                }
        feed(processor, 0, 10)
        // map x = 1 + north: the fix is 0.05 m ahead of the device at 0.1 m north
        assertTrue(processor.enqueue(fix(timestamp(5), 1.0 + 0.15, 2.0)))
        feed(processor, 10, 11)

        assertEquals(0.05, innovation, 1e-9)
        assertEquals(0.1, stateNorth, 1e-9)
        assertEquals(-1.0, translationX, 1e-9)
        assertTrue(results.single().updateApplied)
    }

    @Test
    fun range_hasInnovationAgainstTheHistoricDistance() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 60)
        // at 0.5 s the device is 0.5 m north; the point is 5 m north: distance 4.5 m
        assertTrue(processor.enqueue(range(timestamp(25), 4.6, 0.1, 5.0)))
        feed(processor, 60, 61)

        val result = results.single()
        assertEquals(ExternalMeasurementKind.RANGE, result.kind)
        assertEquals(1, result.innovationSize)
        assertEquals(0.1, result.innovation[0], 1e-9)
        assertEquals(MeasurementStatus.ACCEPTED, result.status)
    }

    @Test
    fun range_toAPointAtTheDevicePosition_isRejectedAsInvalid() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 20)
        // the device is at 0.2 m north at sample 10
        assertTrue(processor.enqueue(range(timestamp(10), 0.0, 0.1, 0.2)))
        feed(processor, 20, 21)

        assertEquals(MeasurementStatus.REJECTED_INVALID, results.single().status)
        assertEquals(1L, processor.externalInvalidCount)
    }

    @Test
    fun filter_atRest_reportsTheNormalisedInnovation() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings()
        )
        val results = collect(processor)
        feed(processor, 0, 20)
        val covariance = PositionCovariance()
        assertTrue(processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED))
        val p = covariance.covariance
        assertTrue(processor.enqueue(fix(timestamp(19), 0.1, 0.05, Double.NaN)))
        processor.processPendingMeasurements(timestamp(19))

        val result = results.single()
        assertEquals(2, result.innovationSize)
        // fix covariance 0.01 m² on the diagonal
        val s00 = p[0] + 0.01
        val s01 = p[1]
        val s10 = p[3]
        val s11 = p[4] + 0.01
        val det = s00 * s11 - s01 * s10
        val dx = result.innovation[0]
        val dy = result.innovation[1]
        val expected = (s11 * dx * dx - (s01 + s10) * dx * dy + s00 * dy * dy) / det
        assertEquals(expected, result.normalisedInnovationSquared, 1e-9 * expected)
        assertTrue(expected > 0.0)
    }

    @Test
    fun filter_withThreeDimensionalFixAndRange_reportsFiniteNormalisedInnovation() {
        val processor = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings()
        )
        val results = collect(processor)
        feed(processor, 0, 20)
        assertTrue(processor.enqueue(fix(timestamp(10), 0.1, 0.05, 0.02)))
        assertTrue(processor.enqueue(range(timestamp(12), 3.0, 0.1, 4.0, pointVariance = 0.01)))
        processor.processPendingMeasurements(timestamp(19))

        assertEquals(2, results.size)
        for (result in results) {
            assertTrue(result.normalisedInnovationSquared.isFinite())
            assertTrue(result.normalisedInnovationSquared > 0.0)
        }
        assertEquals(3, results[0].innovationSize)
    }

    @Test
    fun withoutFilter_normalisedInnovationIsNaN() {
        val processor = movingProcessor()
        val results = collect(processor)
        feed(processor, 0, 10)
        assertTrue(processor.enqueue(fix(timestamp(5), 0.1, 0.0)))
        feed(processor, 10, 11)

        assertTrue(results.single().normalisedInnovationSquared.isNaN())
    }

    @Test
    fun reset_clearsQueueHistoryAndCounters() {
        val processor = movingProcessor()
        feed(processor, 0, 10)
        assertTrue(processor.enqueue(fix(timestamp(20), 0.4, 0.0)))
        assertFalse(processor.enqueue(fix(timestamp(5), Double.NaN, 0.0)))
        assertEquals(1L, processor.externalInvalidCount)

        processor.reset()

        assertEquals(0L, processor.externalInvalidCount)
        assertEquals(0L, processor.externalDroppedCount)
        // not ready again until the first sample
        assertFalse(processor.enqueue(fix(timestamp(5), 0.1, 0.0)))
        val results = collect(processor)
        feed(processor, 0, 30)
        assertTrue(results.isEmpty())
    }

    @Test
    fun mapOutputs_withRightHandedMapAndQuarterTurn_followTheAlignment() {
        val processor = movingProcessor()
        processor.mapAlignment.set(10.0, 5.0, 0.0, PI / 2.0)
        feed(processor, 0, 51)

        val position = DoubleArray(3)
        val velocity = DoubleArray(3)
        processor.getMapPosition(position)
        processor.getMapVelocity(velocity)

        // 1 m north with north along the map y axis
        assertEquals(10.0, position[0], 1e-6)
        assertEquals(6.0, position[1], 1e-6)
        assertEquals(0.0, position[2], 1e-6)
        assertEquals(0.0, velocity[0], 1e-6)
        assertEquals(1.0, velocity[1], 1e-6)
        assertEquals(PI / 2.0, processor.getMapHeading(), 1e-6)
    }

    @Test
    fun mapOutputs_withImageMap_mirrorTheYAxis() {
        val processor = movingProcessor()
        processor.mapFrame = MapFrame(yDown = true)
        processor.mapAlignment.set(10.0, 5.0, 0.0, PI / 2.0)
        feed(processor, 0, 51)

        val position = DoubleArray(3)
        processor.getMapPosition(position)

        assertEquals(10.0, position[0], 1e-6)
        assertEquals(4.0, position[1], 1e-6)
        assertEquals(-PI / 2.0, processor.getMapHeading(), 1e-6)
    }

    @Test
    fun mapOutputs_withWrongArraySize_throw() {
        val processor = movingProcessor()
        val results = listOf(
            runCatching { processor.getMapPosition(DoubleArray(2)) },
            runCatching { processor.getMapVelocity(DoubleArray(4)) }
        )

        assertTrue(results.all { it.exceptionOrNull() is IllegalArgumentException })
    }

    @Test
    fun positionCovariance_inMapFrame_isTheRotatedNedCovariance() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        processor.mapAlignment.set(0.0, 0.0, 0.0, PI / 2.0)
        feed(processor, 0, 20)
        val ned = PositionCovariance()
        val map = PositionCovariance()

        assertTrue(processor.getPositionCovariance(ned, PositionFrame.LOCAL_NED))
        assertTrue(processor.getPositionCovariance(map, PositionFrame.MAP))

        assertEquals(PositionFrame.MAP, map.frame)
        // x is the north axis and y is minus the east axis: variances are those of N and E
        assertEquals(ned.covariance[0], map.covariance[0], 1e-12)
        assertEquals(ned.covariance[4], map.covariance[4], 1e-12)
        assertEquals(ned.covariance[8], map.covariance[8], 1e-12)
        // without filter there is nothing to report
        assertFalse(LocalPoseProcessor().getPositionCovariance(map, PositionFrame.MAP))
    }

    @Test
    fun processing_tenSecondsAt500HzWithAMeasurementEvery10ms_doesNotAllocateAfterWarmUp() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings()
        )
        var count = 0
        processor.externalMeasurementListener =
            com.irurueta.android.navigation.inertial.processors.external
                .OnExternalMeasurementProcessedListener { count++ }
        val fixMeasurement = PositionFixMeasurement()
        val rangeMeasurement = RangeMeasurement()
        val covariance = covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = measurement()
        val bean = ManagementFactory.getThreadMXBean() as com.sun.management.ThreadMXBean
        val threadId = Thread.currentThread().id
        var index = 0

        // one pass is 10 s of samples at 500 Hz with a measurement every 10 ms (5 samples)
        fun runTenSeconds() {
            for (i in 0 until SAMPLES_PER_RUN) {
                val t = START + index * RATE_INTERVAL
                processor.process(attitude, accelerometer, t)
                if (index > 10 && index % SAMPLES_PER_MEASUREMENT == 0) {
                    val taken = t - 3 * RATE_INTERVAL
                    if ((index / SAMPLES_PER_MEASUREMENT) % 2 == 0) {
                        fixMeasurement.set(taken, 0, 0.0, 0.0, 0.0, covariance)
                        processor.enqueue(fixMeasurement)
                    } else {
                        rangeMeasurement.set(taken, 1, 5.0, 0.1, 5.0, 0.0, 0.0)
                        processor.enqueue(rangeMeasurement)
                    }
                }
                index++
            }
        }

        runTenSeconds()
        // the first reading of the counter allocates by itself
        bean.getThreadAllocatedBytes(threadId)
        // a one-off allocation of the JVM (compilation, class loading) may fall in a window: a
        // per-sample allocation would show in every one
        var smallest = Long.MAX_VALUE
        for (window in 0 until 3) {
            val before = bean.getThreadAllocatedBytes(threadId)
            runTenSeconds()
            smallest = minOf(smallest, bean.getThreadAllocatedBytes(threadId) - before)
        }

        assertEquals(0L, smallest)
        assertTrue(count > 0)
    }

    @Test
    fun getMapPositionAt_withoutExternalSettings_isNotAvailable() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        feed(processor, 0, 10)
        val result = marked()

        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            processor.getMapPositionAt(timestamp(5), result)
        )

        assertUntouched(result)
    }

    @Test
    fun getMapPositionAt_beforeTheFirstSample_isNotAvailable() {
        val processor = movingProcessor()
        val result = marked()

        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            processor.getMapPositionAt(timestamp(0), result)
        )

        assertUntouched(result)
    }

    @Test
    fun getMapPositionAt_atTheLastSample_equalsTheCurrentMapPosition() {
        for (yDown in booleanArrayOf(false, true)) {
            val processor = movingProcessor()
            processor.mapFrame = MapFrame(yDown = yDown)
            processor.mapAlignment.set(10.0, 5.0, 1.5, PI / 3.0)
            val current = DoubleArray(3)
            val result = marked()

            // from the first sample on
            for (last in intArrayOf(1, 2, 51)) {
                feed(processor, if (last == 1) 0 else last - 1, last)
                processor.getMapPosition(current)

                assertEquals(
                    HistoricPositionStatus.AVAILABLE,
                    processor.getMapPositionAt(timestamp(last - 1), result)
                )

                assertEquals(timestamp(last - 1), result.timestampNs)
                assertEquals(current.toList(), result.position.toList())
            }
            // no filter: no covariance, and the values left by an earlier use are cleared
            assertEquals(HistoricCovarianceSource.NONE, result.covarianceSource)
            assertFalse(result.hasCovariance)
            assertEquals(PositionFrame.MAP, result.covariance.frame)
            assertTrue(result.covariance.covariance.all { it == 0.0 })
        }
    }

    @Test
    fun getMapPositionAt_atAnEarlierSample_equalsWhatWasReadThen() {
        val processor = movingProcessor()
        processor.mapAlignment.set(10.0, 5.0, 0.0, PI / 2.0)
        val read = ArrayList<DoubleArray>()
        for (i in 0 until 51) {
            feed(processor, i, i + 1)
            read.add(DoubleArray(3).also { processor.getMapPosition(it) })
        }
        val result = HistoricMapPosition()

        // no correction was applied, so the history is what was published
        for (i in intArrayOf(0, 1, 20, 49, 50)) {
            assertEquals(
                HistoricPositionStatus.AVAILABLE,
                processor.getMapPositionAt(timestamp(i), result)
            )
            assertEquals(timestamp(i), result.timestampNs)
            for (k in 0 until 3) {
                assertEquals(read[i][k], result.position[k], 1e-12)
            }
        }
        // 1 m/s north with north along the map y axis: 0.4 m at sample 20
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(20), result))
        assertEquals(10.0, result.position[0], 1e-9)
        assertEquals(5.4, result.position[1], 1e-9)

        // between two samples the position is interpolated
        val between = timestamp(20) + INTERVAL / 4
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(between, result))
        assertEquals(between, result.timestampNs)
        for (k in 0 until 3) {
            assertEquals(0.75 * read[20][k] + 0.25 * read[21][k], result.position[k], 1e-12)
        }
    }

    @Test
    fun getMapPositionAt_afterTheLastSample_isInFuture() {
        val processor = movingProcessor()
        feed(processor, 0, 10)
        val result = marked()

        assertEquals(
            HistoricPositionStatus.IN_FUTURE,
            processor.getMapPositionAt(timestamp(9) + 1L, result)
        )

        assertUntouched(result)
    }

    @Test
    fun getMapPositionAt_olderThanTheWindowOrThanTheFirstSample_isTooOld() {
        val processor = movingProcessor(ExternalMeasurementSettings(historyWindowSeconds = 0.2))
        feed(processor, 0, 5)
        val result = marked()

        // inside the window, but before the first sample
        assertEquals(
            HistoricPositionStatus.TOO_OLD,
            processor.getMapPositionAt(timestamp(0) - 1L, result)
        )
        assertUntouched(result)

        feed(processor, 5, 60)

        // the ring still holds the state of 0.3 s ago, but the window is 0.2 s
        assertEquals(
            HistoricPositionStatus.TOO_OLD,
            processor.getMapPositionAt(timestamp(44), result)
        )
        assertEquals(
            HistoricPositionStatus.TOO_OLD,
            processor.getMapPositionAt(timestamp(49) - 1L, result)
        )
        assertUntouched(result)
        // exactly at the limit of the window
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            processor.getMapPositionAt(timestamp(49), result)
        )
        assertEquals(0.98, result.position[0], 1e-9)
    }

    @Test
    fun getMapPositionAt_afterTheMapAlignmentChanges_usesTheNewAlignment() {
        val processor = movingProcessor()
        feed(processor, 0, 51)
        val result = HistoricMapPosition()
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(25), result))
        assertEquals(0.5, result.position[0], 1e-9)
        assertEquals(0.0, result.position[1], 1e-9)

        // changed in place and assigned: the past position is expressed with the alignment of now
        processor.mapAlignment.set(10.0, 5.0, 2.0, PI / 2.0)
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(25), result))
        assertEquals(10.0, result.position[0], 1e-9)
        assertEquals(5.5, result.position[1], 1e-9)
        assertEquals(2.0, result.position[2], 1e-6)

        processor.mapAlignment = MapAlignment().set(-1.0, 3.0, 0.0, PI)
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(25), result))
        assertEquals(-1.5, result.position[0], 1e-9)
        assertEquals(3.0, result.position[1], 1e-9)
    }

    @Test
    fun getMapPositionAt_withFilter_givesTheCurrentCovariance() {
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings()
        )
        processor.mapAlignment.set(10.0, 5.0, 0.0, PI / 3.0)
        feed(processor, 0, 51)
        val current = PositionCovariance()
        assertTrue(processor.getPositionCovariance(current, PositionFrame.MAP))
        val result = HistoricMapPosition()

        for (index in intArrayOf(10, 50)) {
            assertEquals(
                HistoricPositionStatus.AVAILABLE,
                processor.getMapPositionAt(timestamp(index), result)
            )

            assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
            assertTrue(result.hasCovariance)
            assertEquals(PositionFrame.MAP, result.covariance.frame)
            assertEquals(current.covariance.toList(), result.covariance.covariance.toList())
        }
        assertTrue(result.covariance.covariance[0] > 0.0)
    }

    @Test
    fun getMapPositionAt_afterReset_isNotAvailableUntilANewSample() {
        val processor = movingProcessor()
        feed(processor, 0, 10)
        val result = marked()
        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(5), marked()))

        processor.reset()

        assertEquals(HistoricPositionStatus.NOT_AVAILABLE, processor.getMapPositionAt(timestamp(5), result))
        assertEquals(HistoricPositionStatus.NOT_AVAILABLE, processor.getMapPositionAt(timestamp(9), result))
        assertUntouched(result)

        feed(processor, 10, 11)

        assertEquals(HistoricPositionStatus.AVAILABLE, processor.getMapPositionAt(timestamp(10), result))
        // the device is at the start again
        assertEquals(0.0, result.position[0], 0.0)
        // the states of before the reset are gone
        assertEquals(HistoricPositionStatus.TOO_OLD, processor.getMapPositionAt(timestamp(5), result))
    }

    @Test
    fun getMapPositionAt_afterAdoptingThePipelineOfAnotherProcessor_isNotAvailableUntilANewSample() {
        val old = movingProcessor()
        feed(old, 0, 10)
        assertEquals(HistoricPositionStatus.AVAILABLE, old.getMapPositionAt(timestamp(5), marked()))
        val replacement = movingProcessor()
        val result = marked()

        replacement.adoptExternalMeasurements(old)

        // the history of the replaced processor is not the one of the new start frame
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            replacement.getMapPositionAt(timestamp(5), result)
        )
        assertEquals(HistoricPositionStatus.NOT_AVAILABLE, old.getMapPositionAt(timestamp(5), result))
        assertUntouched(result)

        feed(replacement, 10, 12)

        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            replacement.getMapPositionAt(timestamp(11), result)
        )
        assertEquals(0.02, result.position[0], 1e-9)
        assertEquals(
            HistoricPositionStatus.TOO_OLD,
            replacement.getMapPositionAt(timestamp(5), result)
        )
    }

    @Test
    fun getMapPositionAt_doesNotAllocate() {
        val iterations = 2_000
        val quaternion = Quaternion()

        // reference: what the Quaternion setters of one interpolation per query allocate when
        // another test left the class instrumented by MockK (zero otherwise, see StateHistoryTest)
        fun setters() {
            for (i in 0 until 4 * iterations) {
                quaternion.a = 1.0
                quaternion.b = 0.0
                quaternion.c = 0.0
                quaternion.d = 0.0
            }
        }

        for (filter in booleanArrayOf(false, true)) {
            val processor = LocalPoseProcessor(
                initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
                filterSettings = if (filter) PoseFilterSettings() else null,
                externalSettings = ExternalMeasurementSettings()
            )
            processor.mapAlignment.set(10.0, 5.0, 0.0, PI / 3.0)
            feed(processor, 0, 51)
            val result = HistoricMapPosition()
            var available = 0

            fun run() {
                for (i in 0 until iterations) {
                    val t = timestamp(i % 50) + (i % 7) * 1_000_000L
                    // every status of a processor with samples
                    if (processor.getMapPositionAt(t, result) == HistoricPositionStatus.AVAILABLE) {
                        available++
                    }
                    processor.getMapPositionAt(timestamp(50), result)
                    processor.getMapPositionAt(timestamp(51), result)
                    processor.getMapPositionAt(timestamp(0) - INTERVAL, result)
                }
            }

            run()
            run()
            setters()
            setters()

            val reference = minAllocatedBytes { setters() }
            assertEquals(reference, minAllocatedBytes { run() })
            assertTrue(available > 0)
            assertEquals(
                if (filter) HistoricCovarianceSource.CURRENT else HistoricCovarianceSource.NONE,
                result.covarianceSource
            )
        }
    }

    @Test
    fun processing_tenSecondsAt500HzWithQueriesOfAPastPosition_doesNotAllocateAfterWarmUp() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings()
        )
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = measurement()
        val result = HistoricMapPosition()
        var index = 0
        var available = 0

        // one pass is 10 s of samples at 500 Hz with a query of 6 ms ago every 5 samples
        fun runTenSeconds() {
            for (i in 0 until SAMPLES_PER_RUN) {
                val t = START + index * RATE_INTERVAL
                processor.process(attitude, accelerometer, t)
                if (index > 10 && index % SAMPLES_PER_MEASUREMENT == 0 &&
                    processor.getMapPositionAt(t - 3 * RATE_INTERVAL, result) ==
                    HistoricPositionStatus.AVAILABLE
                ) {
                    available++
                }
                index++
            }
        }

        runTenSeconds()

        // one-off allocations of the virtual machine (compilation) fall in the first windows: with
        // 3 windows the smallest was sometimes 352 or 744 bytes, a per-sample allocation would show
        // in every one
        assertEquals(0L, minAllocatedBytes { runTenSeconds() })
        assertTrue(available > 0)
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
    }

    private fun collect(processor: LocalPoseProcessor): ArrayList<ExternalMeasurementResult> {
        val results = ArrayList<ExternalMeasurementResult>()
        processor.externalMeasurementListener =
            com.irurueta.android.navigation.inertial.processors.external
                .OnExternalMeasurementProcessedListener {
                    val copy = ExternalMeasurementResult()
                    copy.copyFrom(it)
                    results.add(copy)
                }
        return results
    }

    /**
     * Result with recognisable values, to check that a query that does not answer
     * [HistoricPositionStatus.AVAILABLE] leaves it as it was (see [assertUntouched]).
     *
     * @return a new marked result.
     */
    private fun marked(): HistoricMapPosition {
        val result = HistoricMapPosition()
        result.timestampNs = MARK_TIMESTAMP
        result.position.fill(MARK)
        result.covariance.covariance.fill(MARK)
        result.covarianceSource = HistoricCovarianceSource.CURRENT
        return result
    }

    /**
     * Asserts that a result made by [marked] still holds its marks.
     *
     * @param result result to check.
     */
    private fun assertUntouched(result: HistoricMapPosition) {
        assertEquals(MARK_TIMESTAMP, result.timestampNs)
        assertTrue(result.position.all { it == MARK })
        assertTrue(result.covariance.covariance.all { it == MARK })
        assertEquals(PositionFrame.MAP, result.covariance.frame)
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
    }

    private fun movingProcessor(
        settings: ExternalMeasurementSettings = ExternalMeasurementSettings()
    ) = LocalPoseProcessor(
        initialVelocity = NEDVelocity(1.0, 0.0, 0.0),
        externalSettings = settings
    ).also { assertNotNull(it.externalSettings) }

    private fun feed(processor: LocalPoseProcessor, from: Int, to: Int) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = measurement()
        for (i in from until to) {
            processor.process(attitude, accelerometer, timestamp(i))
        }
    }

    private fun fix(
        timestampNs: Long,
        x: Double,
        y: Double,
        height: Double = 0.0
    ): PositionFixMeasurement {
        val measurement = PositionFixMeasurement()
        measurement.set(
            timestampNs, 7, x, y, height,
            covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
        )
        return measurement
    }

    private fun range(
        timestampNs: Long,
        rangeMeters: Double,
        standardDeviation: Double,
        x: Double,
        pointVariance: Double = 0.0
    ): RangeMeasurement {
        val measurement = RangeMeasurement()
        measurement.set(
            timestampNs, 3, rangeMeters, standardDeviation, x, 0.0, 0.0,
            covarianceMatrix(pointVariance, 0.0, 0.0, 0.0, pointVariance, 0.0, 0.0, 0.0, pointVariance)
        )
        return measurement
    }

    /** Accelerometer at rest with identity attitude (NED body axes). */
    private fun measurement() = AccelerometerSensorMeasurement(
        ax = 0.0f,
        ay = 0.0f,
        az = G.toFloat(),
        sensorType = AccelerometerSensorType.ACCELEROMETER,
        sensorCoordinateSystem = SensorCoordinateSystem.ENU
    )

    private fun timestamp(index: Int) = START + index * INTERVAL

    private companion object {
        const val G = LocalPoseProcessor.STANDARD_GRAVITY

        const val START = 1_000_000_000L

        const val INTERVAL = 20_000_000L

        const val RATE_INTERVAL = 2_000_000L

        const val SAMPLES_PER_RUN = 5_000

        const val SAMPLES_PER_MEASUREMENT = 5

        /** Value written in every entry of a marked result. */
        const val MARK = 77.0

        /** Timestamp of a marked result, in nanoseconds. */
        const val MARK_TIMESTAMP = 123L
    }
}
