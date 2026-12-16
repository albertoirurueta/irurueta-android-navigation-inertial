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
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementUpdater
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

/**
 * Floor (constant height) constraint of [LocalPoseProcessor] with synthetic samples: the
 * attitude is the identity and the specific force along the down axis is `−(g + a_up) + bias`,
 * so the true height is known. Without gyroscope measurements the device is never stationary
 * (it "walks"); with zero angular speed it is detected at rest after the window of the detector.
 */
class LocalPoseProcessorFloorConstraintTest {

    @Test
    fun floorConstraint_byDefault_isOffAndOutputIsIdentical() {
        val default = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val explicit = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(floorConstraintEnabled = false)
        )
        val enabled = LocalPoseProcessor(filterSettings = settings())
        val a = Rig(default)
        val b = Rig(explicit)
        val c = Rig(enabled)

        a.run(10.0, bias = BIAS)
        b.run(10.0, bias = BIAS)
        c.run(10.0, bias = BIAS)

        assertEquals(down(default), down(explicit), 0.0)
        assertEquals(FloorConstraintState.INACTIVE, default.floorConstraintState)
        assertEquals(0, default.floorUpdateCount)
        assertEquals(0, default.rejectedFloorUpdateCount)
        assertEquals(0.0, default.suspendedSeconds, 0.0)
        assertTrue(default.getFloorReferenceHeight().isNaN())
        // the comparison is not vacuous: the enabled constraint changes the result
        assertTrue(abs(down(default)) > 5.0 * abs(down(enabled)))
    }

    @Test
    fun floorConstraint_withoutFilter_doesNothing() {
        val processor = LocalPoseProcessor()
        val rig = Rig(processor)

        rig.run(2.0, bias = BIAS)

        assertEquals(FloorConstraintState.INACTIVE, processor.floorConstraintState)
        assertEquals(0, processor.floorUpdateCount)
        assertTrue(processor.notifyFloorChange())
        assertTrue(processor.setFloorReferenceHeight(1.0))
        rig.run(1.0, bias = BIAS)
        assertEquals(FloorConstraintState.INACTIVE, processor.floorConstraintState)
    }

    @Test
    fun floorConstraint_whileWalking_isAppliedAndHoldsTheHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)

        rig.run(10.0, bias = BIAS)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertTrue(processor.floorUpdateCount > 0)
        assertEquals(0, processor.rejectedFloorUpdateCount)
        assertEquals(0.0, processor.suspendedSeconds, 0.0)
        assertEquals(0, processor.filterFaultCount)
        assertEquals(0.0, processor.getFloorReferenceHeight(), 1e-3)
        assertTrue(abs(down(processor)) < 0.3)
    }

    @Test
    fun floorConstraint_whileStationary_isNotApplied() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(0.2, gyroscope = true)
        assertFalse(processor.isStationary)

        rig.run(3.0, gyroscope = true)
        assertTrue(processor.isStationary)
        val countAtRest = processor.floorUpdateCount
        rig.run(2.0, gyroscope = true)

        assertEquals(countAtRest, processor.floorUpdateCount)
        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
    }

    @Test
    fun gate_rejectsAnInnovationOutsideTheRegionAndKeepsTheState() {
        // a gate that nothing but a null innovation passes, with a height that drifts
        val gated = LocalPoseProcessor(filterSettings = settings(floorGateConfidence = 1e-9))
        val off = LocalPoseProcessor(filterSettings = PoseFilterSettings())

        Rig(gated).run(2.0, bias = BIAS)
        Rig(off).run(2.0, bias = BIAS)

        assertEquals(FloorConstraintState.ACTIVE, gated.floorConstraintState)
        assertTrue(gated.rejectedFloorUpdateCount > 150)
        assertEquals(down(off), down(gated), 1e-3)
    }

    @Test
    fun explicitReference_isMeasuredFromTheMapAlignmentHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        processor.mapAlignment.set(0.0, 0.0, 1.2, 0.0)
        assertTrue(processor.setFloorReferenceHeight(1.2))

        Rig(processor).run(1.0)

        assertEquals(1.2, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(0.0, down(processor), 0.05)
        assertTrue(processor.floorUpdateCount > 0)
    }

    @Test
    fun explicitReference_cleared_capturesTheCurrentHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        assertTrue(processor.setFloorReferenceHeight(0.3))
        rig.run(0.5, bias = BIAS)
        assertEquals(0.3, processor.getFloorReferenceHeight(), 1e-12)

        assertTrue(processor.setFloorReferenceHeight(null))
        rig.run(0.01)

        assertEquals(-down(processor), processor.getFloorReferenceHeight(), 0.05)
        assertTrue(abs(processor.getFloorReferenceHeight() - 0.3) > 1e-6)
    }

    @Test
    fun nonFiniteHeights_areRejected() {
        val processor = LocalPoseProcessor(filterSettings = settings())

        assertFalse(processor.setFloorReferenceHeight(Double.NaN))
        assertFalse(processor.notifyFloorChange(Double.POSITIVE_INFINITY))
    }

    @Test
    fun ramp_suspendsTheConstraintAndItResumesAfterwards() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(2.0)
        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)

        // climb: 2 m/s² for 1 s, then coast at 2 m/s
        rig.run(1.0, upAcceleration = 2.0)
        rig.run(1.0)
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)
        assertTrue(processor.suspendedSeconds > 0.0)
        val updates = processor.floorUpdateCount

        // stop: -2 m/s² for 1 s, then rest (still walking, no gyroscope)
        rig.run(1.0, upAcceleration = -2.0)
        rig.run(0.3)
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)
        assertEquals(updates, processor.floorUpdateCount)
        rig.run(8.0, gyroscope = true)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertTrue(-down(processor) > 1.0)
        // the reference follows the new height
        assertEquals(-down(processor), processor.getFloorReferenceHeight(), 0.1)
    }

    @Test
    fun suspension_doesNotDependOnTheSampleRate() {
        val seconds = DoubleArray(3)
        val rates = intArrayOf(50, 200, 500)
        for (i in rates.indices) {
            val processor = LocalPoseProcessor(filterSettings = settings())
            val rig = Rig(processor, rates[i])
            rig.run(2.0)
            rig.run(1.0, upAcceleration = 2.0)
            rig.run(1.0)
            rig.run(1.0, upAcceleration = -2.0)
            rig.run(6.0, gyroscope = true)
            seconds[i] = processor.suspendedSeconds
            assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        }

        assertTrue(seconds[0] > 1.0)
        assertEquals(seconds[0], seconds[1], 0.5)
        assertEquals(seconds[0], seconds[2], 0.5)
    }

    @Test
    fun notifyFloorChange_withoutHeight_suspendsAndReanchorsToTheCurrentHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)

        assertTrue(processor.notifyFloorChange())
        rig.run(0.1)
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)

        rig.run(3.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertTrue(processor.suspendedSeconds in 0.9..2.0)
        assertEquals(-down(processor), processor.getFloorReferenceHeight(), 0.05)
    }

    @Test
    fun notifyFloorChange_withHeight_setsTheReferenceAndSuspendsUntilQuiet() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)

        assertTrue(processor.notifyFloorChange(3.0))
        rig.run(0.1)

        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)
        assertEquals(3.0, processor.getFloorReferenceHeight(), 1e-12)
        val updates = processor.floorUpdateCount
        rig.run(0.5)
        assertEquals(updates, processor.floorUpdateCount)
    }

    @Test
    fun notifyFloorChange_withHeightFarFromTheEstimate_movesTheHeightToIt() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)

        assertTrue(processor.notifyFloorChange(3.0))
        rig.run(5.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(3.0, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(-3.0, down(processor), 0.05)
        assertEquals(0, processor.filterFaultCount)
    }

    @Test
    fun explicitReference_closeToTheEstimate_isKept() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(5.0)

        assertTrue(processor.setFloorReferenceHeight(0.45))
        rig.run(10.0)

        assertEquals(0.0, processor.suspendedSeconds, 0.0)
        assertEquals(0.45, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(-0.45, down(processor), 0.05)
    }

    @Test
    fun notifyFloorChange_withHeightCloseToTheEstimate_isKept() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(5.0)

        assertTrue(processor.notifyFloorChange(0.45))
        rig.run(10.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(0.45, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(-0.45, down(processor), 0.05)
    }

    @Test
    fun explicitReference_farFromTheEstimate_movesTheHeightToIt() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)

        assertTrue(processor.setFloorReferenceHeight(2.0))
        rig.run(5.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(2.0, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(-2.0, down(processor), 0.05)
    }

    @Test
    fun climb_beforeTheDetectionIsNotLost() {
        for (rate in intArrayOf(50, 200, 500)) {
            val processor = LocalPoseProcessor(filterSettings = settings())
            val rig = Rig(processor, rate)
            rig.run(5.0)

            // 0.8 m/s reached in 0.4 s, held for 3.35 s: 3 m, then walking on the new floor
            rig.run(0.4, upAcceleration = 2.0)
            rig.run(3.36)
            rig.run(0.4, upAcceleration = -2.0)
            rig.run(8.0)

            assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
            // without the corrections given back the error is above 2 m
            assertEquals(-3.0, down(processor), 0.1)
        }
    }

    @Test
    fun explicitReference_whenTheAlignmentHeightChanges_keepsTheMapHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        assertTrue(processor.setFloorReferenceHeight(1.2))
        rig.run(1.0)
        assertEquals(1.2, mapHeight(processor), 0.01)

        // as the alignment estimated from a fix with height does
        processor.mapAlignment.height += 2.0
        rig.run(5.0)

        assertEquals(1.2, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(1.2, mapHeight(processor), 0.01)
        assertEquals(0.0, processor.suspendedSeconds, 0.0)
    }

    @Test
    fun explicitReference_whileSuspended_isTakenWhenTheConstraintResumes() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.climbHalfway()
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)

        // close to the height at this moment
        val before = down(processor)
        assertTrue(processor.setFloorReferenceHeight(-before + 0.3))
        rig.run(0.01)
        assertEquals(before, down(processor), 0.05)
        rig.finishClimb()

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(-before + 0.3, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(before - 0.3, down(processor), 0.05)
    }

    @Test
    fun explicitReference_clearedWhileSuspended_keepsTheHeightOfTheClimb() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.climbHalfway()
        assertTrue(processor.notifyFloorChange(3.0))
        rig.run(0.1)

        assertTrue(processor.setFloorReferenceHeight(null))
        rig.finishClimb()

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(-2.85, down(processor), 0.25)
        assertEquals(-down(processor), processor.getFloorReferenceHeight(), 0.05)
    }

    @Test
    fun reset_afterAReportedFloorChange_keepsTheNewHeight() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        assertTrue(processor.setFloorReferenceHeight(1.2))
        Rig(processor).run(1.0)
        assertTrue(processor.notifyFloorChange(4.2))

        processor.mapAlignment.height = 4.2
        processor.reset()
        Rig(processor).run(3.0)

        assertEquals(4.2, processor.getFloorReferenceHeight(), 1e-12)
        assertEquals(0.0, down(processor), 0.05)
    }

    @Test
    fun reset_afterLeavingTheFloorOfTheExplicitReference_capturesTheStartHeight() {
        for (reported in listOf(true, false)) {
            val processor = LocalPoseProcessor(filterSettings = settings())
            assertTrue(processor.setFloorReferenceHeight(1.2))
            val rig = Rig(processor)
            if (reported) {
                rig.run(1.0)
                assertTrue(processor.notifyFloorChange())
                rig.run(0.1)
            } else {
                rig.climbHalfway()
            }
            assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)

            processor.mapAlignment.height = 4.2
            processor.reset()
            Rig(processor).run(3.0)

            assertEquals(4.2, processor.getFloorReferenceHeight(), 0.01)
            assertEquals(0.0, down(processor), 0.05)
        }
    }

    @Test
    fun explicitReference_doesNotChangeADistanceInProgress() {
        val processor = LocalPoseProcessor(
            filterSettings = settings(), distanceSettings = DistanceSettings()
        )
        val rig = Rig(processor)
        rig.run(1.0)
        assertTrue(processor.markDistanceStart())
        rig.run(1.0)

        assertTrue(processor.setFloorReferenceHeight(1.0))
        rig.run(5.0)

        val distance = DistanceEstimate()
        assertTrue(processor.getDistance(distance))
        assertEquals(-1.0, down(processor), 0.05)
        assertEquals(0.0, distance.displacement[2], 0.05)
        assertEquals(0.0, distance.pathLength3d, 0.1)
    }

    @Test
    fun notifyFloorChange_withHeight_completesTheClimbOfADistanceInProgress() {
        val processor = LocalPoseProcessor(
            filterSettings = settings(), distanceSettings = DistanceSettings()
        )
        val rig = Rig(processor)
        rig.run(1.0)
        assertTrue(processor.markDistanceStart())
        rig.climbHalfway()

        assertTrue(processor.notifyFloorChange(3.4))
        rig.finishClimb()

        val distance = DistanceEstimate()
        assertTrue(processor.getDistance(distance))
        assertEquals(-3.4, down(processor), 0.05)
        assertEquals(-3.4, distance.displacement[2], 0.05)
    }

    @Test
    fun climbLongerThanFiveWindows_resumesAtTheHeightReached() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(5.0)

        // 1 m/s held for 13.5 s: 14 m
        rig.run(0.5, upAcceleration = 2.0)
        rig.run(13.5)
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)
        assertTrue(processor.suspendedSeconds > 10.0)
        rig.run(0.5, upAcceleration = -2.0)
        rig.run(5.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(-14.0, down(processor), 0.5)
        assertEquals(-down(processor), processor.getFloorReferenceHeight(), 0.05)
    }

    @Test
    fun notifyFloorChange_lastCallBeforeASampleWins() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)

        assertTrue(processor.notifyFloorChange(2.0))
        assertTrue(processor.notifyFloorChange(4.0))
        rig.run(0.1)

        assertEquals(4.0, processor.getFloorReferenceHeight(), 1e-12)
    }

    @Test
    fun reset_onTheFloorOfTheExplicitReference_keepsIt() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        assertTrue(processor.setFloorReferenceHeight(0.2))
        Rig(processor).run(1.0)

        processor.reset()
        assertTrue(processor.getFloorReferenceHeight().isNaN())
        Rig(processor).run(1.0)

        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(0.2, processor.getFloorReferenceHeight(), 1e-12)
    }

    @Test
    fun reset_clearsTheStateAndTheQueuedFloorChange() {
        val processor = LocalPoseProcessor(filterSettings = settings())
        val rig = Rig(processor)
        rig.run(1.0)
        assertTrue(processor.notifyFloorChange())
        rig.run(0.5)
        assertEquals(FloorConstraintState.SUSPENDED, processor.floorConstraintState)
        assertTrue(processor.floorUpdateCount > 0)
        assertTrue(processor.suspendedSeconds > 0.0)
        // a floor change queued but not applied is discarded by the reset
        assertTrue(processor.notifyFloorChange())

        processor.reset()

        assertEquals(FloorConstraintState.INACTIVE, processor.floorConstraintState)
        assertEquals(0, processor.floorUpdateCount)
        assertEquals(0, processor.rejectedFloorUpdateCount)
        assertEquals(0.0, processor.suspendedSeconds, 0.0)
        assertTrue(processor.getFloorReferenceHeight().isNaN())

        Rig(processor).run(1.0)
        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertEquals(0.0, processor.suspendedSeconds, 0.0)
    }

    @Test
    fun verticalVelocityUpdate_whenEnabled_isAppliedWithThePositionUpdate() {
        val without = LocalPoseProcessor(filterSettings = settings())
        val with = LocalPoseProcessor(
            filterSettings = settings(floorVerticalVelocityUpdateEnabled = true)
        )
        Rig(without).run(10.0, bias = BIAS)
        Rig(with).run(10.0, bias = BIAS)

        val v = DoubleArray(3)
        with.getVelocity(v)
        val vWithout = DoubleArray(3)
        without.getVelocity(vWithout)

        assertTrue(with.floorUpdateCount > 0)
        assertTrue(abs(v[2]) <= abs(vWithout[2]) + 1e-12)
        assertTrue(abs(down(with)) < 0.3)
        assertEquals(0, with.filterFaultCount)
    }

    @Test
    fun noiseWhoseSquareUnderflows_isAFilterFault() {
        val processor = LocalPoseProcessor(
            filterSettings = settings(floorHeightNoiseStandardDeviation = 1e-200)
        )

        Rig(processor).run(1.0)

        assertTrue(processor.filterFaultCount > 0)
        assertEquals(0, processor.floorUpdateCount)
    }

    @Test
    fun verticalVelocityNoiseWhoseSquareUnderflows_isAFilterFault() {
        val processor = LocalPoseProcessor(
            filterSettings = settings(
                floorVerticalVelocityUpdateEnabled = true,
                floorVerticalVelocityNoiseStandardDeviation = 1e-200
            )
        )

        Rig(processor).run(1.0)

        assertTrue(processor.filterFaultCount > 0)
    }

    @Test
    fun callerUpdater_isNotAffectedByTheFloorConstraint() {
        var calls = 0
        val processor = LocalPoseProcessor(
            filterSettings = settings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.externalMeasurementUpdater = ExternalMeasurementUpdater { _, _, _, _ ->
            calls++
            false
        }
        val rig = Rig(processor)
        rig.run(1.0)
        val fix = PositionFixMeasurement()
        fix.set(
            rig.timestamp(rig.index - 1), 1, 0.1, 0.0, Double.NaN,
            covarianceMatrix(0.25, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 1e-4)
        )
        assertTrue(processor.enqueue(fix))

        rig.run(1.0)

        assertEquals(1, calls)
        assertEquals(FloorConstraintState.ACTIVE, processor.floorConstraintState)
        assertTrue(processor.floorUpdateCount > 0)
        assertEquals(0, processor.rejectedFixCount)
    }

    private fun settings(
        floorGateConfidence: Double = PoseFilterSettings.DEFAULT_FLOOR_GATE_CONFIDENCE,
        floorHeightNoiseStandardDeviation: Double =
            PoseFilterSettings.DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION,
        floorVerticalVelocityUpdateEnabled: Boolean = false,
        floorVerticalVelocityNoiseStandardDeviation: Double =
            PoseFilterSettings.DEFAULT_FLOOR_VERTICAL_VELOCITY_NOISE_STANDARD_DEVIATION,
        floorChangeVelocityThresholdMetersPerSecond: Double =
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND,
        floorChangeHeightThresholdMeters: Double =
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS
    ) = PoseFilterSettings(
        floorConstraintEnabled = true,
        floorGateConfidence = floorGateConfidence,
        floorHeightNoiseStandardDeviation = floorHeightNoiseStandardDeviation,
        floorVerticalVelocityUpdateEnabled = floorVerticalVelocityUpdateEnabled,
        floorVerticalVelocityNoiseStandardDeviation = floorVerticalVelocityNoiseStandardDeviation,
        floorChangeVelocityThresholdMetersPerSecond = floorChangeVelocityThresholdMetersPerSecond,
        floorChangeHeightThresholdMeters = floorChangeHeightThresholdMeters
    )

    private fun mapHeight(processor: LocalPoseProcessor): Double {
        val position = DoubleArray(3)
        processor.getMapPosition(position)
        return position[2]
    }

    private fun down(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[2]
    }

    /**
     * Feeds samples to a processor at a constant rate, continuing where the previous call ended.
     */
    private class Rig(private val processor: LocalPoseProcessor, private val rate: Int = RATE) {
        var index = 0
            private set

        private val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)

        fun timestamp(sample: Int) = START + sample * (1_000_000_000L / rate)

        /** Walks 2 s and climbs 1.5 m. */
        fun climbHalfway() {
            run(2.0)
            run(0.5, upAcceleration = 2.0)
            run(1.25)
        }

        /** Climbs 1.35 m more (2.85 m in total, with the stop) and walks on the new floor. */
        fun finishClimb() {
            run(1.1)
            run(0.5, upAcceleration = -2.0)
            run(8.0)
        }

        fun run(
            seconds: Double,
            upAcceleration: Double = 0.0,
            bias: Double = 0.0,
            gyroscope: Boolean = false
        ) {
            val accelerometer = AccelerometerSensorMeasurement(
                ax = 0.0f,
                ay = 0.0f,
                az = (-(LocalPoseProcessor.STANDARD_GRAVITY + upAcceleration) + bias).toFloat(),
                sensorType = AccelerometerSensorType.ACCELEROMETER,
                sensorCoordinateSystem = SensorCoordinateSystem.NED
            )
            val gyro = if (gyroscope) {
                GyroscopeSensorMeasurement(
                    sensorType = GyroscopeSensorType.GYROSCOPE,
                    sensorCoordinateSystem = SensorCoordinateSystem.NED
                )
            } else {
                null
            }
            val end = index + Math.round(seconds * rate).toInt()
            while (index < end) {
                if (gyro != null) {
                    processor.process(attitude, accelerometer, gyro, timestamp(index))
                } else {
                    processor.process(attitude, accelerometer, timestamp(index))
                }
                index++
            }
        }
    }

    private companion object {
        const val START = 1_000_000_000L
        const val RATE = 100

        /** Vertical specific force error, in m/s²: the height drifts without the constraint. */
        const val BIAS = 0.05
    }
}
