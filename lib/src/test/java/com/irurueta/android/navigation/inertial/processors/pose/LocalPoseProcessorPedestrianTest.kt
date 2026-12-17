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

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.pdr.ActivityState
import com.irurueta.android.navigation.inertial.processors.pose.pdr.BoresightSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.util.logging.Logger
import kotlin.math.hypot

/**
 * Pedestrian dead reckoning of [LocalPoseProcessor] on the walking scenario of the simulation
 * fixture (typical phone errors, true attitude): the first 14 m of the walk are a straight line at the
 * cruise speed, then come the turns and the stop.
 */
class LocalPoseProcessorPedestrianTest {

    @Test
    fun pedestrian_byDefault_isOffAndOutputIsIdentical() {
        val streams = streams()
        val default = processor(streams, null)
        val again = processor(streams, null)
        val on = processor(streams, PedestrianSettings())

        val offResult = run(default, streams, STRAIGHT_SECONDS)
        val againResult = run(again, streams, STRAIGHT_SECONDS)
        val onResult = run(on, streams, STRAIGHT_SECONDS)

        assertEquals(offResult[0], againResult[0], 0.0)
        assertEquals(offResult[1], againResult[1], 0.0)
        assertEquals(offResult[2], againResult[2], 0.0)
        assertEquals(0, default.stepCount)
        assertEquals(ActivityState.UNKNOWN, default.activityState)
        assertEquals(0, default.pedestrianUpdateCount)
        assertEquals(0, default.rejectedPedestrianUpdateCount)
        // the comparison is not vacuous: enabling it changes the result
        assertNotEquals(offResult[2], onResult[2], 1e-6)
    }

    @Test
    fun pedestrian_withoutFilter_isRejected() {
        try {
            LocalPoseProcessor(pedestrianSettings = PedestrianSettings())
            fail("expected IllegalArgumentException")
        } catch (e: IllegalArgumentException) {
            assertTrue(e.message!!.contains("filterSettings"))
        }
    }

    @Test
    fun pedestrian_whileWalking_countsStepsAndAppliesUpdates() {
        val streams = streams()
        val processor = processor(streams, PedestrianSettings())

        run(processor, streams, STRAIGHT_SECONDS)

        assertEquals(ActivityState.WALKING, processor.activityState)
        // 1.9 steps per second for about 10 s, less the steps spent to recognise the gait
        assertTrue("steps ${processor.stepCount}", processor.stepCount in 12..22)
        assertTrue(processor.pedestrianUpdateCount > 5)
    }

    @Test
    fun pedestrian_whileWalking_boundsThePositionDrift() {
        val streams = streams()
        val off = run(processor(streams, null), streams, STRAIGHT_SECONDS)
        val velocity = run(processor(streams, calibrated()), streams, STRAIGHT_SECONDS)

        LOGGER.info("PDR|straight|off ${off[2]}|velocity ${velocity[2]}")
        assertTrue("velocity ${velocity[2]} off ${off[2]}", velocity[2] < 0.5 * off[2])
    }

    @Test
    fun pedestrian_atRest_appliesNoUpdate() {
        val streams = streams()
        val processor = processor(streams, PedestrianSettings())
        // the stop of the walk is between 30 and 35 s: stop feeding the stream when it starts
        var updatesAtStopStart = -1
        var updatesAtStopEnd = 0
        val injected = Quaternion()
        val attitudes = streams.attitudes(Source.TRUE)
        for (i in attitudes.indices) {
            if (streams.times[i] > streams.stopEndSeconds) {
                break
            }
            HeadingOffsets.rotateAboutDown(checkNotNull(attitudes[i]), 0.0, injected)
            processor.process(
                injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i]
            )
            if (streams.isStop(i)) {
                if (updatesAtStopStart < 0 && processor.activityState == ActivityState.AT_REST) {
                    updatesAtStopStart = processor.pedestrianUpdateCount
                }
                updatesAtStopEnd = processor.pedestrianUpdateCount
            }
        }

        assertTrue("never at rest", updatesAtStopStart >= 0)
        assertEquals(updatesAtStopStart, updatesAtStopEnd)
        assertEquals(ActivityState.AT_REST, processor.activityState)
    }

    @Test
    fun pedestrian_outlierSpeed_isRejectedByTheGate() {
        val streams = streams()
        // a step length of 30 m is a speed of about 60 m/s, far outside of the gate
        val settings = PedestrianSettings(stepLength = StepLengthSettings(c0 = 30.0))
        val processor = processor(streams, settings)

        run(processor, streams, STRAIGHT_SECONDS)

        assertTrue(processor.rejectedPedestrianUpdateCount > 0)
        assertEquals(0, processor.pedestrianUpdateCount)
    }

    @Test
    fun pedestrian_stepLengthCalibration_movesC0TowardsTheTrueValueWithFixes() {
        val streams = streams()
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true),
            pedestrianSettings = PedestrianSettings(estimateStepLength = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0], streams.trueMapY[0], streams.startHeight,
            HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
        )
        val initial = processor.stepLengthOffset
        val attitudes = streams.attitudes(Source.TRUE)
        val injected = Quaternion()
        var nextFixSeconds = 3.0
        for (i in attitudes.indices) {
            if (streams.times[i] > 14.0) {
                break
            }
            if (streams.times[i] >= nextFixSeconds) {
                val fix = PositionFixMeasurement()
                fix.set(
                    streams.timestamps[i], 1, streams.trueMapX[i], streams.trueMapY[i],
                    streams.startHeight, covarianceMatrix(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)
                )
                assertTrue(processor.enqueue(fix))
                nextFixSeconds += 3.0
            }
            HeadingOffsets.rotateAboutDown(checkNotNull(attitudes[i]), 0.0, injected)
            processor.process(
                injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i]
            )
        }

        assertEquals(0.5, initial, 0.0)
        // the true offset of the gait is 0.64 m
        assertTrue("c0 ${processor.stepLengthOffset}", processor.stepLengthOffset > 0.55)
        assertTrue("c0 ${processor.stepLengthOffset}", processor.stepLengthOffset < 0.75)
        assertTrue(processor.stepLengthOffsetVariance < StepLengthSettings().c0Variance)
    }

    @Test
    fun pedestrian_withoutCalibration_c0IsNotChangedByFixes() {
        val processor = processor(streams(), PedestrianSettings())

        run(processor, streams(), STRAIGHT_SECONDS)

        assertEquals(PedestrianSettings().stepLength.c0, processor.stepLengthOffset, 0.0)
        assertEquals(0.0, processor.boresightAngle, 0.0)
    }

    @Test
    fun pedestrian_estimateBoresightWithoutFixes_appliesNoUpdate() {
        val streams = streams()
        val processor = processor(streams, PedestrianSettings(estimateBoresight = true))

        run(processor, streams, 25.0)

        // without position fixes nothing measures the walking direction
        assertTrue(processor.stepCount > 0)
        assertEquals(0, processor.pedestrianUpdateCount)
        assertEquals(0.0, processor.boresightAngle, 0.0)
        assertEquals(Math.PI, processor.boresightStandardDeviation, 1e-12)
    }

    @Test
    fun pedestrian_fixedBoresight_isAppliedWithoutEstimation() {
        val streams = streams()
        val right = run(processor(streams, calibrated()), streams, STRAIGHT_SECONDS)
        val wrong = run(
            processor(
                streams,
                calibrated().toBuilder()
                    .setBoresight(BoresightSettings(initialAngle = Math.toRadians(35.0))).build()
            ),
            streams, STRAIGHT_SECONDS
        )

        assertTrue("right ${right[2]} wrong ${wrong[2]}", wrong[2] > right[2] + 1.0)
    }

    @Test
    fun withoutPedestrianSettings_theEstimatesAreNaN() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())

        assertTrue(processor.stepLengthOffset.isNaN())
        assertTrue(processor.stepLengthOffsetVariance.isNaN())
        assertTrue(processor.boresightAngle.isNaN())
        assertTrue(processor.boresightStandardDeviation.isNaN())
    }

    @Test
    fun reset_clearsThePedestrianState() {
        val streams = streams()
        val processor = processor(streams, PedestrianSettings())
        run(processor, streams, STRAIGHT_SECONDS)
        assertTrue(processor.stepCount > 0)
        assertTrue(processor.pedestrianUpdateCount > 0)

        processor.reset()

        assertEquals(0, processor.stepCount)
        assertEquals(0, processor.pedestrianUpdateCount)
        assertEquals(0, processor.rejectedPedestrianUpdateCount)
        assertEquals(ActivityState.UNKNOWN, processor.activityState)
    }

    @Test
    fun pedestrian_handheldMotion_isNotCountedAsSteps() {
        val streams = streams()
        val processor = processor(streams, PedestrianSettings())
        // standing at the start: before the walk begins the activity is not walking
        run(processor, streams, 0.5)

        assertNotEquals(ActivityState.WALKING, processor.activityState)
        assertEquals(0, processor.stepCount)
    }

    private fun calibrated() = PedestrianSettings(stepLength = StepLengthSettings(c0 = TRUE_C0))

    private fun streams() = cached ?: HeadingAidingFixture.streams(50, 1, false).also { cached = it }

    private fun processor(
        streams: HeadingAidingFixture.Streams,
        pedestrian: PedestrianSettings?
    ) = LocalPoseProcessor(
        initialVelocity = NEDVelocity(
            streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
        ),
        filterSettings = PoseFilterSettings(),
        pedestrianSettings = pedestrian
    )

    /**
     * Feeds the processor until [untilSeconds] and returns the final north and east
     * displacement and the horizontal distance to the truth, from the start of the stream.
     */
    private fun run(
        processor: LocalPoseProcessor,
        streams: HeadingAidingFixture.Streams,
        untilSeconds: Double,
        restart: Boolean = true
    ): DoubleArray {
        val attitudes = streams.attitudes(Source.TRUE)
        val injected = Quaternion()
        val displacement = DoubleArray(3)
        var start = 0
        if (!restart) {
            start = nextIndex[processor] ?: 0
        }
        var last = start
        for (i in start until attitudes.size) {
            if (streams.times[i] > untilSeconds) {
                break
            }
            HeadingOffsets.rotateAboutDown(checkNotNull(attitudes[i]), 0.0, injected)
            processor.process(
                injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i]
            )
            last = i + 1
        }
        nextIndex[processor] = last
        val index = (last - 1).coerceAtLeast(0)
        processor.getNedDisplacement(displacement)
        val trueNorth = streams.trueMapY[index] - streams.trueMapY[0]
        val trueEast = streams.trueMapX[index] - streams.trueMapX[0]
        return doubleArrayOf(
            displacement[0], displacement[1],
            hypot(displacement[0] - trueNorth, displacement[1] - trueEast)
        )
    }

    private val nextIndex = HashMap<LocalPoseProcessor, Int>()

    private companion object {
        val LOGGER: Logger = Logger.getLogger(LocalPoseProcessorPedestrianTest::class.java.name)

        const val STRAIGHT_SECONDS = 10.0

        /** `c0` that gives the true step length of the simulated gait (0.737 m). */
        const val TRUE_C0 = 0.64
        var cached: HeadingAidingFixture.Streams? = null
    }
}
