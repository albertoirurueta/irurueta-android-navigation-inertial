/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture
import com.irurueta.android.navigation.inertial.simulation.scenarios.WalkingWifiScenario
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Events of [OnReinitialisationListener] raised by [LocalPoseProcessor]: exactly one per
 * re-initialisation, with the size of the change of the position, and none otherwise.
 *
 * Most tests use a device at rest at the origin of the start frame with a known identity
 * alignment, so that the only thing that moves the position is a measurement. Positions have a
 * standard deviation of 1 m, fixes of 0.5 m per axis and ranges of 0.5 m.
 */
class LocalPoseProcessorReinitialisationListenerTest {

    @Test
    fun positionReinitialisation_horizontalFix_eventIsTheChangeOfTheDisplacementOfThatSample() {
        assertPositionEvent(Fix(OUTLIER, EAST_OUTLIER, null))
    }

    @Test
    fun positionReinitialisation_fixWithHeight_eventIsTheChangeOfTheDisplacementOfThatSample() {
        assertPositionEvent(Fix(OUTLIER, EAST_OUTLIER, DOWN_OUTLIER))
    }

    @Test
    fun rangeReinitialisation_keepsThePositionAndHasTheNewStateInsideTheCall() {
        val processor = processor()
        val displacement = DoubleArray(3)
        val deviations = DoubleArray(3)
        var calls = 0
        processor.reinitialisationListener = object : IgnoringListener() {
            override fun onRangeCovarianceReinitialised(
                timestampNs: Long,
                sourceId: Int,
                positionStandardDeviationMeters: Double
            ) {
                calls++
                processor.getNedDisplacement(displacement)
                assertTrue(processor.getPositionStandardDeviations(deviations))
                assertEquals(1, processor.rangeReinitialisationCount)
                assertTrue(deviations[0] >= positionStandardDeviationMeters - 1e-9)
                assertTrue(deviations[1] >= positionStandardDeviationMeters - 1e-9)
            }
        }

        run(processor, 100, ranges = displacedRanges(51..60))

        assertEquals(1, calls)
        assertEquals(0.0, displacement[0], 1e-6)
        assertEquals(0.0, displacement[1], 1e-6)
        assertEquals(0.0, displacement[2], 1e-6)
    }

    @Test
    fun acceptedSkippedAndRejectedFixes_raiseNoEvent() {
        val processor = processor(minInterval = 1.5, fixCount = 3)
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        run(
            processor, 300,
            fixes = mapOf(
                51 to Fix(0.1), 61 to Fix(0.1), 151 to Fix(OUTLIER), 161 to Fix(OUTLIER)
            )
        )

        assertEquals(1, processor.appliedFixCount)
        assertEquals(1, processor.skippedFixCount)
        assertEquals(2, processor.rejectedFixCount)
        assertTrue(events.positions.isEmpty())
        assertTrue(events.ranges.isEmpty())
    }

    @Test
    fun inflatedFixes_raiseNoEvent() {
        val processor = processor(action = PositionFixGateAction.INFLATE, fixCount = 1)
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        run(processor, 200, fixes = mapOf(51 to Fix(OUTLIER), 101 to Fix(3 * OUTLIER)))

        assertEquals(2, processor.inflatedFixCount)
        assertTrue(events.positions.isEmpty())
        assertTrue(events.ranges.isEmpty())
    }

    @Test
    fun acceptedInflatedAndRejectedRanges_raiseNoEvent() {
        val accepting = processor()
        val inflating = processor(action = PositionFixGateAction.INFLATE)
        val rejecting = processor()
        val events = RecordingReinitialisationListener()
        accepting.reinitialisationListener = events
        inflating.reinitialisationListener = events
        rejecting.reinitialisationListener = events

        run(accepting, 100, ranges = mapOf(51 to Range(0.5)))
        run(inflating, 100, ranges = displacedRanges(51..60))
        // one short of the count of the rejections of two access points
        run(rejecting, 100, ranges = displacedRanges(51..53))

        assertEquals(0, accepting.rejectedRangeCount)
        assertTrue(inflating.inflatedRangeCount > 0)
        assertEquals(3, rejecting.rejectedRangeCount)
        assertTrue(events.positions.isEmpty())
        assertTrue(events.ranges.isEmpty())
    }

    @Test
    fun twoPositionReinitialisations_raiseTwoEvents() {
        val processor = processor(fixCount = 3)
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        run(
            processor, 360,
            fixes = mapOf(
                51 to Fix(OUTLIER), 101 to Fix(OUTLIER), 151 to Fix(OUTLIER),
                201 to Fix(-OUTLIER), 251 to Fix(-OUTLIER), 301 to Fix(-OUTLIER)
            )
        )

        assertEquals(2, processor.reinitialisationCount)
        assertEquals(2, events.positions.size)
        assertEquals(timestamp(151), events.positions[0][0].toLong())
        assertEquals(timestamp(301), events.positions[1][0].toLong())
        assertEquals(OUTLIER, events.positions[0][3].toDouble(), 1e-6)
        assertEquals(-2 * OUTLIER, events.positions[1][3].toDouble(), 1e-6)
    }

    @Test
    fun twoRangeReinitialisations_raiseTwoEvents() {
        val processor = processor()
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events

        // after the first one the position follows the ranges; then they go back to the origin
        run(
            processor, 300,
            ranges = displacedRanges(51..80) + (201..230).associateWith {
                if (it % 2 == 0) Range(0.0) else Range(0.0, -AP, SOURCE_SOUTH)
            }
        )

        assertEquals(2, processor.rangeReinitialisationCount)
        assertEquals(2, events.ranges.size)
        assertTrue(events.ranges[0][0].toLong() < events.ranges[1][0].toLong())
        assertTrue(events.positions.isEmpty())
    }

    @Test
    fun removedListener_reinitialisationsStillHappen() {
        val byFixes = processor(fixCount = 1)
        val byRanges = processor()
        val events = RecordingReinitialisationListener()
        byFixes.reinitialisationListener = events
        byFixes.reinitialisationListener = null
        byRanges.reinitialisationListener = null

        run(byFixes, 60, fixes = mapOf(51 to Fix(OUTLIER)))
        run(byRanges, 100, ranges = displacedRanges(51..60))

        assertEquals(1, byFixes.reinitialisationCount)
        assertEquals(1, byRanges.rangeReinitialisationCount)
        assertTrue(events.positions.isEmpty())
    }

    @Test
    fun positionReinitialisation_listenerThrows_exceptionPropagatesAndIsNotAFilterFault() {
        val processor = processor(fixCount = 1)
        val reference = processor(fixCount = 1)
        processor.reinitialisationListener = object : IgnoringListener() {
            override fun onPositionReinitialised(
                timestampNs: Long,
                sourceId: Int,
                profile: Int,
                deltaNorthMeters: Double,
                deltaEastMeters: Double,
                deltaDownMeters: Double
            ) = throw IllegalStateException(LISTENER_ERROR)
        }
        val fixes = mapOf(51 to Fix(OUTLIER))

        val error = assertThrows(IllegalStateException::class.java) {
            run(processor, 60, fixes = fixes)
        }
        run(reference, 52, fixes = fixes)

        assertEquals(LISTENER_ERROR, error.message)
        assertEquals(1, processor.reinitialisationCount)
        assertSameStateWithoutFaults(reference, processor)
        // the event is not raised again and the next samples are processed
        run(processor, 60, from = 52)
        assertEquals(0, processor.filterFaultCount)
    }

    @Test
    fun rangeReinitialisation_listenerThrows_exceptionPropagatesAndIsNotAFilterFault() {
        val processor = processor()
        val reference = processor()
        processor.reinitialisationListener = object : IgnoringListener() {
            override fun onRangeCovarianceReinitialised(
                timestampNs: Long,
                sourceId: Int,
                positionStandardDeviationMeters: Double
            ) = throw IllegalStateException(LISTENER_ERROR)
        }

        val error = assertThrows(IllegalStateException::class.java) {
            run(processor, 100, ranges = displacedRanges(51..60))
        }
        // the fourth range re-initialises the covariance
        run(reference, 55, ranges = displacedRanges(51..54))

        assertEquals(LISTENER_ERROR, error.message)
        assertEquals(1, processor.rangeReinitialisationCount)
        assertSameStateWithoutFaults(reference, processor)
    }

    @Test
    fun walkingScenario_wrongStartWithFixes_eventsEqualTheCounter() {
        val (processor, events) = walk(
            PoseFilterSettings(positionFixReinitialisationCount = 2), FIX_START_ERROR, useRanges = false
        )

        assertTrue(processor.reinitialisationCount > 0)
        assertEquals(processor.reinitialisationCount, events.positions.size)
        assertEquals(processor.rangeReinitialisationCount, events.ranges.size)
    }

    @Test
    fun walkingScenario_wrongStartWithRanges_eventsEqualTheCounter() {
        val (processor, events) = walk(
            PoseFilterSettings(rangeUpdateMode = RangeUpdateMode.RANGES),
            RANGE_START_ERROR,
            useRanges = true
        )

        assertTrue(processor.rangeReinitialisationCount > 0)
        assertEquals(processor.reinitialisationCount, events.positions.size)
        assertEquals(processor.rangeReinitialisationCount, events.ranges.size)
    }

    /**
     * Re-initialises the position with three consecutive [far] fixes and checks that the single
     * event is the change of the displacement across the sample that processed the last one, and
     * that the getters already hold the new position inside the call.
     */
    private fun assertPositionEvent(far: Fix) {
        val processor = processor(fixCount = 3)
        val events = RecordingReinitialisationListener()
        val inside = DoubleArray(3)
        processor.reinitialisationListener = object : IgnoringListener() {
            override fun onPositionReinitialised(
                timestampNs: Long,
                sourceId: Int,
                profile: Int,
                deltaNorthMeters: Double,
                deltaEastMeters: Double,
                deltaDownMeters: Double
            ) {
                processor.getNedDisplacement(inside)
                events.onPositionReinitialised(
                    timestampNs, sourceId, profile, deltaNorthMeters, deltaEastMeters,
                    deltaDownMeters
                )
            }
        }
        val fixes = mapOf(51 to far, 101 to far, 151 to far)
        val before = DoubleArray(3)
        val after = DoubleArray(3)

        run(processor, 151, fixes = fixes)
        processor.getNedDisplacement(before)
        assertTrue(events.positions.isEmpty())
        run(processor, 152, fixes = fixes, from = 151)
        processor.getNedDisplacement(after)

        assertEquals(1, processor.reinitialisationCount)
        assertEquals(1, events.positions.size)
        val event = events.positions.single()
        assertEquals(timestamp(151), event[0].toLong())
        assertEquals(SOURCE, event[1].toInt())
        for (i in 0 until 3) {
            assertEquals(after[i] - before[i], event[3 + i].toDouble(), 1e-6)
            assertEquals(after[i], inside[i], 1e-6)
        }
        assertEquals(far.north, event[3].toDouble(), 1e-6)
        assertEquals(far.east, event[4].toDouble(), 1e-6)
        val down = far.down
        if (down == null) {
            assertEquals(0.0, event[5].toDouble(), 0.0)
        } else {
            assertTrue(abs(event[5].toDouble()) > 1.0)
            assertEquals(down, event[5].toDouble(), 1e-6)
        }
        assertTrue(events.ranges.isEmpty())
    }

    /**
     * Checks that two processors have the same displacement and position covariance, and that
     * neither has had a filter fault.
     */
    private fun assertSameStateWithoutFaults(
        expected: LocalPoseProcessor,
        actual: LocalPoseProcessor
    ) {
        assertEquals(0, expected.filterFaultCount)
        assertEquals(0, actual.filterFaultCount)
        val expectedValues = DoubleArray(3)
        val actualValues = DoubleArray(3)
        expected.getNedDisplacement(expectedValues)
        actual.getNedDisplacement(actualValues)
        assertArrayEquals(expectedValues, actualValues, 0.0)
        assertTrue(expected.getPositionStandardDeviations(expectedValues))
        assertTrue(actual.getPositionStandardDeviations(actualValues))
        assertArrayEquals(expectedValues, actualValues, 0.0)
    }

    /**
     * Runs the walk of [WalkingWifiScenario.standard] at 50 Hz with the true attitude, a start
     * position wrong by [startErrorMeters] and either its synthetic fixes or its ranges.
     */
    private fun walk(
        settings: PoseFilterSettings,
        startErrorMeters: Double,
        useRanges: Boolean
    ): Pair<LocalPoseProcessor, RecordingReinitialisationListener> {
        val data = WalkingWifiScenario.standard(50, 1)
        val streams = HeadingAidingFixture.Streams(data, Double.POSITIVE_INFINITY)
        val attitudes = streams.attitudes(HeadingAidingFixture.Source.TRUE)
        val pending = if (useRanges) {
            data.ranges.map {
                ExternalRunFixture.Pending(
                    it.deliveryTimestampNs, null, ExternalRunFixture.rangeOf(it, data.floorPlan)
                )
            }
        } else {
            data.syntheticFixes.map {
                ExternalRunFixture.Pending(it.deliveryTimestampNs, ExternalRunFixture.fixOf(it), null)
            }
        }.sortedBy { it.deliveryNs }
        val velocity = streams.startVelocityNed
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(velocity[0], velocity[1], velocity[2]),
            filterSettings = settings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0] + startErrorMeters, streams.trueMapY[0], streams.startHeight,
            HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )
        val events = RecordingReinitialisationListener()
        processor.reinitialisationListener = events
        var next = 0
        for (i in attitudes.indices) {
            val attitude = attitudes[i] ?: continue
            while (next < pending.size && pending[next].deliveryNs <= streams.timestamps[i]) {
                val item = pending[next++]
                item.fix?.let { assertTrue(processor.enqueue(it)) }
                item.range?.let { assertTrue(processor.enqueue(it)) }
            }
            processor.process(
                attitude, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i]
            )
        }
        return processor to events
    }

    /** Ranges of two access points measured [FAR] metres north of where the processor starts. */
    private fun displacedRanges(samples: IntRange) = samples.associateWith {
        if (it % 2 == 0) Range(-FAR) else Range(FAR, -AP, SOURCE_SOUTH)
    }

    private fun processor(
        action: PositionFixGateAction = PositionFixGateAction.REJECT,
        minInterval: Double = 0.0,
        fixCount: Int = 5
    ) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = 1.0,
            positionFixGateAction = action,
            positionFixReinitialisationCount = fixCount,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = minInterval,
            rangeUpdateMode = RangeUpdateMode.BOTH,
            rangeGateAction = action,
            positiveRangeInnovationInflation = 1.0,
            rangeNoiseInflation = 1.0,
            minRangeDistanceMeters = 0.0,
            rangeReinitialisationCount = 4
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    )

    /**
     * Feeds the samples `from` (inclusive) to `to` (exclusive) of a device at rest. The fix or
     * range of sample `i` is submitted right before it with the time of sample `i - 1`.
     */
    private fun run(
        processor: LocalPoseProcessor,
        to: Int,
        fixes: Map<Int, Fix> = emptyMap(),
        ranges: Map<Int, Range> = emptyMap(),
        from: Int = 0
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
        val covariance = covarianceMatrix(
            VARIANCE, 0.0, 0.0,
            0.0, VARIANCE, 0.0,
            0.0, 0.0, VARIANCE
        )
        val position = DoubleArray(3)
        for (index in from until to) {
            val time = timestamp(index - 1)
            fixes[index]?.let {
                mapFrame.localNedToMap(
                    it.north, it.east, it.down ?: 0.0, processor.mapAlignment, position
                )
                val fix = PositionFixMeasurement()
                val height = if (it.down == null) Double.NaN else position[2]
                fix.set(time, SOURCE, position[0], position[1], height, covariance)
                assertTrue(processor.enqueue(fix))
            }
            ranges[index]?.let {
                mapFrame.localNedToMap(it.accessPoint, 0.0, 0.0, processor.mapAlignment, position)
                val range = RangeMeasurement()
                range.set(
                    time, it.sourceId, abs(it.accessPoint) + it.error, sqrt(VARIANCE),
                    position[0], position[1]
                )
                assertTrue(processor.enqueue(range))
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    /** Listener that ignores every event, for the tests that only need one of the two methods. */
    private open class IgnoringListener : OnReinitialisationListener {
        override fun onPositionReinitialised(
            timestampNs: Long,
            sourceId: Int,
            profile: Int,
            deltaNorthMeters: Double,
            deltaEastMeters: Double,
            deltaDownMeters: Double
        ) = Unit

        override fun onRangeCovarianceReinitialised(
            timestampNs: Long,
            sourceId: Int,
            positionStandardDeviationMeters: Double
        ) = Unit
    }

    /**
     * A fix to submit.
     *
     * @property north offset north of the origin, in metres.
     * @property east offset east of the origin, in metres.
     * @property down offset below the origin, in metres, or `null` for a horizontal-only fix.
     */
    private class Fix(val north: Double, val east: Double = 0.0, val down: Double? = null)

    /**
     * A range to submit.
     *
     * @property error metres by which the measured range exceeds the distance to the point.
     * @property accessPoint metres north of the origin of the located point.
     * @property sourceId identifier of the located point.
     */
    private class Range(val error: Double, val accessPoint: Double = AP, val sourceId: Int = SOURCE)

    private companion object {
        /** Message of the exception thrown by a listener. */
        const val LISTENER_ERROR = "listener"

        const val START = 1_000_000_000L
        const val INTERVAL = 20_000_000L
        const val SOURCE = 7
        const val SOURCE_SOUTH = 8
        const val FAR = 20.0
        const val AP = 30.0
        const val VARIANCE = 0.25
        const val OUTLIER = 20.0
        const val EAST_OUTLIER = -8.0
        const val DOWN_OUTLIER = -6.0
        const val FIX_START_ERROR = 30.0
        const val RANGE_START_ERROR = 15.0
    }
}
