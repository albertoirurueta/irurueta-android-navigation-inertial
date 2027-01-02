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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Built-in updater of ranges of [LocalPoseProcessor]: application, gate, asymmetric inflation,
 * mode matrix and counters.
 *
 * The device is at rest at the origin with a known identity alignment and a position standard
 * deviation of 1 m. The access point is `AP` metres north of it, so a range of `AP + e` means
 * the device is `e` metres south of where the filter believes it is (north displacement `-e`).
 */
class LocalPoseProcessorRangeUpdateTest {

    @Test
    fun range_insideTheGate_isAppliedAndMovesThePositionAwayFromThePoint() {
        val processor = processor()

        run(processor, 60, mapOf(51 to Range(0.5)))

        assertEquals(0, processor.rejectedRangeCount)
        assertEquals(0, processor.inflatedRangeCount)
        assertEquals(0, processor.ignoredRangeCount)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
        assertTrue(north(processor) < -0.2)
        assertTrue(north(processor) > -0.5)
    }

    @Test
    fun range_20MetresLonger_isRejectedAndTheStateIsKept() {
        val processor = processor()

        run(processor, 100, mapOf(51 to Range(20.0)))

        assertEquals(1, processor.rejectedRangeCount)
        assertEquals(0, processor.inflatedRangeCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun range_20MetresLonger_withInflateAction_isAppliedWithASmallCorrection() {
        val processor = processor(action = PositionFixGateAction.INFLATE)

        run(processor, 100, mapOf(51 to Range(20.0)))

        assertEquals(0, processor.rejectedRangeCount)
        assertEquals(1, processor.inflatedRangeCount)
        assertTrue(north(processor) < 0.0)
        // the plain update would move it by about 20 m times P / (P + R)
        assertTrue(north(processor) > -10.0)
    }

    @Test
    fun positiveInnovation_isCorrectedLessThanANegativeOneOfTheSameSize() {
        val longer = processor(positiveInflation = 5.0)
        val shorter = processor(positiveInflation = 5.0)

        run(longer, 60, mapOf(51 to Range(1.0)))
        run(shorter, 60, mapOf(51 to Range(-1.0)))

        assertTrue(Math.abs(north(longer)) < Math.abs(north(shorter)))
        assertTrue(north(longer) < 0.0)
        assertTrue(north(shorter) > 0.0)
    }

    @Test
    fun range_whileUnaligned_isIgnoredAndCounted() {
        val processor = processor(headingAiding = HeadingAidingSettings())

        run(processor, 60, mapOf(51 to Range(0.5)))

        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertEquals(1, processor.ignoredRangeCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun range_withoutHeadingAiding_isIgnored() {
        val processor = processor(headingAiding = null)

        run(processor, 60, mapOf(51 to Range(0.5)))

        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun range_withDefaultMode_isIgnoredAndCounted() {
        val processor = processor(mode = RangeUpdateMode.FIXES)

        run(processor, 60, mapOf(51 to Range(0.5)))

        assertEquals(1, processor.ignoredRangeCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun range_closerThanTheMinimumDistance_isIgnored() {
        val processor = processor(minDistance = 5.0)

        run(processor, 60, mapOf(51 to Range(0.5, accessPoint = 1.0)))

        assertEquals(1, processor.ignoredRangeCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun modeMatrix_fixesAndRanges() {
        for (mode in RangeUpdateMode.values()) {
            val usesFixes = mode != RangeUpdateMode.RANGES
            val usesRanges = mode != RangeUpdateMode.FIXES

            val fixOnly = processor(mode = mode)
            runMixed(fixOnly, 60, fixAt = 51, rangeAt = null)
            val rangeOnly = processor(mode = mode)
            runMixed(rangeOnly, 60, fixAt = null, rangeAt = 51)

            // a fix 1 m north moves the position north, a range 1 m longer moves it south
            assertEquals("fix, $mode", usesFixes, north(fixOnly) > 0.2)
            assertEquals("range, $mode", usesRanges, north(rangeOnly) < -0.2)
            assertEquals(0, fixOnly.rejectedFixCount)
        }
    }

    @Test
    fun rangesMode_stillUsesFixesToAlignWhileUnaligned() {
        val processor = processor(
            mode = RangeUpdateMode.RANGES,
            headingAiding = HeadingAidingSettings(
                useMagneticHeading = true,
                alignmentKnown = false
            )
        )

        run(processor, 60, mapOf(51 to Range(0.5)))

        // without a geo-reference the fix is only stored: the range is ignored while unaligned
        assertEquals(HeadingAidingState.UNALIGNED, processor.headingAidingState)
        assertEquals(1, processor.ignoredRangeCount)
    }

    @Test
    fun rangeAppliedByTheCallerUpdater_isNotGated() {
        var calls = 0
        val updater = ExternalMeasurementUpdater { _, measurement, _, _ ->
            if (measurement is RangeMeasurement) {
                calls++
                true
            } else {
                false
            }
        }
        val processor = processor(updater = updater)

        run(processor, 100, mapOf(51 to Range(20.0)))

        assertEquals(1, calls)
        assertEquals(0, processor.rejectedRangeCount)
        assertEquals(0, processor.inflatedRangeCount)
        assertEquals(0, processor.ignoredRangeCount)
        assertEquals(HeadingAidingState.ALIGNED, processor.headingAidingState)
    }

    @Test
    fun reset_clearsTheRangeCounters() {
        val processor = processor()
        run(processor, 100, mapOf(51 to Range(20.0)))
        assertEquals(1, processor.rejectedRangeCount)
        val other = processor(mode = RangeUpdateMode.FIXES)
        run(other, 60, mapOf(51 to Range(0.5)))
        assertEquals(1, other.ignoredRangeCount)
        val inflating = processor(action = PositionFixGateAction.INFLATE)
        run(inflating, 100, mapOf(51 to Range(20.0)))
        assertEquals(1, inflating.inflatedRangeCount)

        processor.reset()
        other.reset()
        inflating.reset()

        assertEquals(0, processor.rejectedRangeCount)
        assertEquals(0, other.ignoredRangeCount)
        assertEquals(0, inflating.inflatedRangeCount)
    }

    @Test
    fun rejectedRanges_ofTwoAccessPoints_reinitialiseAndThePositionRecovers() {
        val recovering = processor()
        val keeping = processor(reinitialisationCount = 0)

        run(recovering, 100, displacedRanges(51..60))
        run(keeping, 100, displacedRanges(51..60))

        assertEquals(1, recovering.rangeReinitialisationCount)
        assertEquals(4, recovering.rejectedRangeCount)
        assertEquals(FAR, north(recovering), 1.0)
        assertEquals(0, keeping.rangeReinitialisationCount)
        assertEquals(10, keeping.rejectedRangeCount)
        assertEquals(0.0, north(keeping), 1e-9)
    }

    @Test
    fun rejectedRanges_ofASingleAccessPoint_neverReinitialise() {
        val processor = processor()

        run(processor, 100, (51..70).associateWith { Range(20.0) })

        assertEquals(20, processor.rejectedRangeCount)
        assertEquals(0, processor.rangeReinitialisationCount)
        assertEquals(0.0, north(processor), 1e-9)
    }

    @Test
    fun rejectedRanges_amongAcceptedOnes_doNotReinitialise() {
        val processor = processor()

        // two applied ranges after each dropped one, of alternating access points
        run(processor, 100, (51..80).associateWith {
            val error = if (it % 3 == 0) 20.0 else 0.0
            if (it % 2 == 0) Range(error) else Range(error, -AP, SOURCE_SOUTH)
        })

        assertEquals(10, processor.rejectedRangeCount)
        assertEquals(0, processor.rangeReinitialisationCount)
    }

    @Test
    fun reset_clearsTheReinitialisationsAndTheRunOfRejections() {
        val processor = processor()
        run(processor, 100, displacedRanges(51..60))
        assertEquals(1, processor.rangeReinitialisationCount)

        processor.reset()
        assertEquals(0, processor.rangeReinitialisationCount)

        run(processor, 100, displacedRanges(51..53))
        assertEquals(3, processor.rejectedRangeCount)
        processor.reset()
        run(processor, 100, displacedRanges(51..51))
        assertEquals(1, processor.rejectedRangeCount)
        assertEquals(0, processor.rangeReinitialisationCount)
    }

    @Test
    fun reinitialisationListener_isNotifiedOnceWhenRangesReinitialise() {
        val processor = processor()
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        run(processor, 100, displacedRanges(51..60))

        assertEquals(1, events.ranges.size)
        val event = events.ranges.single()
        assertEquals(timestamp(54), event[0].toLong())
        assertEquals(SOURCE, event[1].toInt())
        assertEquals(FAR, event[2].toDouble(), 1.0)
        assertTrue(events.positions.isEmpty())
    }

    /** Ranges of two access points measured [FAR] metres north of where the processor starts. */
    private fun displacedRanges(samples: IntRange) = samples.associateWith {
        if (it % 2 == 0) Range(-FAR) else Range(FAR, -AP, SOURCE_SOUTH)
    }

    private fun processor(
        mode: RangeUpdateMode = RangeUpdateMode.RANGES,
        action: PositionFixGateAction = PositionFixGateAction.REJECT,
        positiveInflation: Double = 1.0,
        minDistance: Double = 0.0,
        headingAiding: HeadingAidingSettings? = HeadingAidingSettings(alignmentKnown = true),
        updater: ExternalMeasurementUpdater? = null,
        reinitialisationCount: Int = 4
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = 1.0,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0,
            rangeUpdateMode = mode,
            rangeGateAction = action,
            positiveRangeInnovationInflation = positiveInflation,
            rangeNoiseInflation = 1.0,
            minRangeDistanceMeters = minDistance,
            rangeReinitialisationCount = reinitialisationCount
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = headingAiding
    ).also { it.externalMeasurementUpdater = updater }

    private fun run(processor: LocalPoseProcessor, to: Int, ranges: Map<Int, Range>) =
        runMixed(processor, to, null, null, ranges)

    /**
     * Feeds samples of a device at rest. A fix 1 m north of the origin is submitted before sample
     * [fixAt] and a range 1 m longer than the distance to the access point before sample
     * [rangeAt]; `ranges` adds more ranges by sample.
     */
    private fun runMixed(
        processor: LocalPoseProcessor,
        to: Int,
        fixAt: Int?,
        rangeAt: Int?,
        ranges: Map<Int, Range> = emptyMap()
    ) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = AccelerometerSensorMeasurement(
            ax = 0.0f,
            ay = 0.0f,
            az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )
        val mapFrame = MapFrame()
        val fixCovariance = covarianceMatrix(
            POINT_VARIANCE, 0.0, 0.0,
            0.0, POINT_VARIANCE, 0.0,
            0.0, 0.0, 1e-4
        )
        val position = DoubleArray(3)
        for (index in 0 until to) {
            val time = timestamp(index - 1)
            if (index == fixAt) {
                mapFrame.localNedToMap(1.0, 0.0, 0.0, processor.mapAlignment, position)
                val fix = PositionFixMeasurement()
                fix.set(time, SOURCE, position[0], position[1], Double.NaN, fixCovariance)
                assertTrue(processor.enqueue(fix))
            }
            val range = if (index == rangeAt) Range(1.0) else ranges[index]
            if (range != null) {
                mapFrame.localNedToMap(range.accessPoint, 0.0, 0.0, processor.mapAlignment, position)
                val measurement = RangeMeasurement()
                measurement.set(
                    time, range.sourceId, abs(range.accessPoint) + range.error, SIGMA, position[0], position[1]
                )
                assertTrue(processor.enqueue(measurement))
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    private fun north(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[0]
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    /**
     * A range to submit.
     *
     * @property error metres by which the measured range exceeds the distance to the point.
     * @property accessPoint metres north of the origin of the located point.
     * @property sourceId identifier of the located point.
     */
    private class Range(val error: Double, val accessPoint: Double = AP, val sourceId: Int = SOURCE)

    private companion object {
        const val START = 1_000_000_000L
        const val INTERVAL = 20_000_000L
        const val SOURCE = 7
        const val SOURCE_SOUTH = 8
        const val FAR = 20.0
        const val AP = 30.0
        const val SIGMA = 0.5
        const val POINT_VARIANCE = 0.25
    }
}
