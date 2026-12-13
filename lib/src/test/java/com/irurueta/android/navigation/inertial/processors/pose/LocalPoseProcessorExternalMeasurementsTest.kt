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
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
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
    }
}
