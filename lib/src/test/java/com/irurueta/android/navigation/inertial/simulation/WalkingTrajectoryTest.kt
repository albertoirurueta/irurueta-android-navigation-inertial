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
package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.IEEErem
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.sign
import kotlin.math.sin
import kotlin.math.sqrt

class WalkingTrajectoryTest {

    @Test
    fun velocity_matchesNumericalDerivativeOfPosition() {
        val traj = mixedWalk()
        var checked = 0
        forEachSmoothTime(traj) { t ->
            val before = traj.truthAt(t - FD_STEP).positionEnu
            val after = traj.truthAt(t + FD_STEP).positionEnu
            val velocity = traj.truthAt(t).velocityEnu
            for (i in 0..2) {
                assertEquals(
                    "t=$t axis=$i", (after[i] - before[i]) / (2.0 * FD_STEP), velocity[i],
                    VELOCITY_TOLERANCE
                )
            }
            checked++
        }
        assertTrue(checked > MIN_CHECKED_SAMPLES)
    }

    @Test
    fun acceleration_matchesNumericalDerivativeOfVelocity() {
        val traj = mixedWalk()
        var checked = 0
        var maxHorizontal = 0.0
        forEachSmoothTime(traj) { t ->
            val before = traj.truthAt(t - FD_STEP).velocityEnu
            val after = traj.truthAt(t + FD_STEP).velocityEnu
            val acceleration = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(
                    "t=$t axis=$i", (after[i] - before[i]) / (2.0 * FD_STEP), acceleration[i],
                    ACCELERATION_TOLERANCE
                )
            }
            maxHorizontal = maxOf(maxHorizontal, abs(acceleration[0]), abs(acceleration[1]))
            checked++
        }
        assertTrue(checked > MIN_CHECKED_SAMPLES)
        // the comparison is not trivially between zeros
        assertTrue(maxHorizontal > 1.0)
    }

    @Test
    fun angularRate_matchesRateFromTwoCloseAttitudes() {
        val traj = mixedWalk()
        var checked = 0
        var turning = 0
        forEachSmoothTime(traj) { t ->
            val expected = finiteDifferenceRate(traj, t, FD_STEP)
            val rate = traj.angularRateDevice(t)
            assertArrayEquals("t=$t", expected, rate, RATE_TOLERANCE)
            assertUnit(traj.truthAt(t).attitude)
            if (abs(rate[2]) > 0.1) {
                turning++
            }
            checked++
        }
        assertTrue(checked > MIN_CHECKED_SAMPLES)
        assertTrue(turning > 50)
    }

    @Test
    fun angularRate_onArcAtCruise_isYawRateAboutEnuUp() {
        val radius = 2.0
        val parameters = WalkingParameters(forwardAmplitudeMeters = 0.0)
        val traj = WalkingTrajectory(
            listOf(WalkSegment.Straight(3.0), WalkSegment.Turn(-PI, radius)), parameters
        )
        // 3 m take 1 + (3 - 0.7) / 1.4 s, so 4 s is on the arc at cruise speed
        val rate = traj.angularRateDevice(4.0)
        val yawRate = -parameters.speedMetersPerSecond / radius
        assertEquals(0.0, rate[0], 0.0)
        assertEquals(yawRate * sin(parameters.tiltRad), rate[1], 1e-12)
        assertEquals(yawRate * cos(parameters.tiltRad), rate[2], 1e-12)
        // device rate rotated to ENU is a pure rotation about up
        val world = rotate(traj.truthAt(4.0).attitude, rate)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, yawRate), world, 1e-12)
        // centripetal acceleration v² / r, horizontal part
        val acceleration = traj.accelerationEnu(4.0)
        assertEquals(
            parameters.speedMetersPerSecond * parameters.speedMetersPerSecond / radius,
            sqrt(acceleration[0] * acceleration[0] + acceleration[1] * acceleration[1]),
            1e-9
        )
    }

    @Test
    fun cruise_verticalAccelerationHasConfiguredStepFrequency() {
        for (frequency in doubleArrayOf(1.5, 1.9, 2.2)) {
            val parameters = WalkingParameters(stepFrequencyHz = frequency)
            val traj = WalkingTrajectory(listOf(WalkSegment.Straight(40.0)), parameters)
            // cruise goes from 1 s to the duration minus 1 s (about 28.6 s)
            assertTrue(traj.durationSeconds > CRUISE_START + CRUISE_WINDOW + 1.0)

            var crossings = 0
            var previous = traj.accelerationEnu(CRUISE_START)[2]
            var peak = 0.0
            val samples = (CRUISE_WINDOW / CRUISE_SAMPLE_PERIOD).toInt()
            for (i in 1..samples) {
                val current = traj.accelerationEnu(CRUISE_START + i * CRUISE_SAMPLE_PERIOD)[2]
                if (current * previous < 0.0) {
                    crossings++
                }
                if (current != 0.0) {
                    previous = current
                }
                peak = maxOf(peak, abs(current))
            }
            // two zero crossings per period
            assertEquals(2.0 * frequency * CRUISE_WINDOW, crossings.toDouble(), 1.0)
            // amplitude A_v (2π f)²
            val omega = 2.0 * PI * frequency
            assertEquals(parameters.verticalAmplitudeMeters * omega * omega, peak, 1e-3)
        }
    }

    @Test
    fun cruise_meanHorizontalSpeedIsConfiguredSpeed() {
        for (frequency in doubleArrayOf(1.5, 1.9, 2.2)) {
            val parameters = WalkingParameters(stepFrequencyHz = frequency, startHeadingRad = 0.4)
            val traj = WalkingTrajectory(listOf(WalkSegment.Straight(40.0)), parameters)
            // a whole number of steps, so the along-track oscillation cancels
            val time = 20.0 / frequency
            val start = traj.truthAt(CRUISE_START).positionEnu
            val end = traj.truthAt(CRUISE_START + time).positionEnu
            val east = end[0] - start[0]
            val north = end[1] - start[1]
            assertEquals(
                parameters.speedMetersPerSecond, sqrt(east * east + north * north) / time, 1e-9
            )
            assertEquals(
                parameters.speedMetersPerSecond * time,
                traj.distanceWalkedAt(CRUISE_START + time) - traj.distanceWalkedAt(CRUISE_START),
                1e-9
            )
            // the instantaneous speed does oscillate
            val speed = traj.truthAt(CRUISE_START).velocityEnu
            assertTrue(
                abs(sqrt(speed[0] * speed[0] + speed[1] * speed[1]) - 1.4) <=
                    parameters.forwardAmplitudeMeters * 2.0 * PI * frequency + 1e-9
            )
        }
    }

    @Test
    fun stop_velocityAndAccelerationAreZeroAndGaitFreezes() {
        val traj = WalkingTrajectory(
            listOf(
                WalkSegment.Straight(5.0), WalkSegment.Stop(STOP_SECONDS),
                WalkSegment.Turn(1.0, 2.0), WalkSegment.Straight(2.0)
            )
        )
        // first block: two ramps of 1 s and (5 - 1.4) / 1.4 s of cruise
        val stopStart = 2.0 + (5.0 - 1.4) / 1.4
        val second = 2.0 + 2.0
        assertEquals(
            stopStart + STOP_SECONDS + 2.0 + (second - 1.4) / 1.4, traj.durationSeconds, 1e-12
        )

        val atStop = traj.truthAt(stopStart).positionEnu
        var t = stopStart
        while (t <= stopStart + STOP_SECONDS) {
            val truth = traj.truthAt(t)
            assertArrayEquals(DoubleArray(3), truth.velocityEnu, 0.0)
            assertArrayEquals(DoubleArray(3), traj.accelerationEnu(t), 0.0)
            assertArrayEquals(DoubleArray(3), traj.angularRateDevice(t), 0.0)
            assertArrayEquals(atStop, truth.positionEnu, 0.0)
            assertEquals(5.0, traj.distanceWalkedAt(t), 0.0)
            assertFalse(traj.isWalkingAt(t))
            t += 0.05
        }

        // the height at the stop depends on the gait phase there: carry height to 2 A_v above
        val parameters = traj.parameters
        val phase = 2.0 * PI * 5.0 / parameters.stepLengthMeters
        assertEquals(
            parameters.carryHeightMeters +
                parameters.verticalAmplitudeMeters * (1.0 - cos(phase)),
            atStop[2], 1e-12
        )
        assertEquals(5.0 + parameters.forwardAmplitudeMeters * sin(phase), atStop[0], 1e-12)

        assertFalse(traj.isWalkingAt(0.0))
        assertTrue(traj.isWalkingAt(0.5))
        assertTrue(traj.isWalkingAt(stopStart - 0.5))
        assertTrue(traj.isWalkingAt(stopStart + STOP_SECONDS + 0.5))
        assertFalse(traj.isWalkingAt(traj.durationSeconds))
    }

    @Test
    fun ramps_startAndEndAtRestWithoutAccelerationStep() {
        val traj = mixedWalk()
        for (t in doubleArrayOf(0.0, traj.durationSeconds)) {
            assertArrayEquals(DoubleArray(3), traj.truthAt(t).velocityEnu, 0.0)
            assertArrayEquals(DoubleArray(3), traj.accelerationEnu(t), 0.0)
        }
        // C2 ramp: the acceleration grows from zero, it does not jump
        val early = traj.accelerationEnu(1e-4)
        assertTrue(sqrt(early[0] * early[0] + early[1] * early[1] + early[2] * early[2]) < 1e-3)
        // the distance walked never decreases
        var previous = 0.0
        var t = 0.0
        while (t <= traj.durationSeconds) {
            val distance = traj.distanceWalkedAt(t)
            assertTrue(distance >= previous)
            previous = distance
            t += 0.01
        }
    }

    @Test
    fun endPosition_isAnalyticEndOfPath() {
        val start = doubleArrayOf(1.0, 2.0, 0.5)
        val parameters = WalkingParameters(startPositionEnu = start)
        val traj = WalkingTrajectory(
            listOf(
                WalkSegment.Straight(5.0), WalkSegment.Turn(PI / 2.0, 2.0),
                WalkSegment.Stop(1.0), WalkSegment.Straight(3.0)
            ),
            parameters
        )
        val length = 5.0 + PI + 3.0
        assertEquals(length, traj.pathLengthMeters, 1e-12)
        assertEquals(floor(length / parameters.stepLengthMeters).toInt(), traj.stepCount)
        assertEquals(length, traj.distanceWalkedAt(traj.durationSeconds), 1e-12)
        assertEquals(PI / 2.0, traj.walkingHeadingRadAt(traj.durationSeconds), 1e-12)
        assertEquals(0.0, traj.walkingHeadingRadAt(0.0), 0.0)

        // east 5 m, a quarter of a circle of 2 m to the left, north 3 m: (7, 5) from the start.
        // The gait freezes with the phase of the end: up to A_f along the track (north here)
        // and up to 2 A_v of height.
        val phase = 2.0 * PI * length / parameters.stepLengthMeters
        val end = traj.truthAt(traj.durationSeconds).positionEnu
        assertEquals(start[0] + 7.0, end[0], 1e-9)
        assertEquals(
            start[1] + 5.0 + parameters.forwardAmplitudeMeters * sin(phase), end[1], 1e-9
        )
        assertEquals(
            start[2] + parameters.carryHeightMeters +
                parameters.verticalAmplitudeMeters * (1.0 - cos(phase)),
            end[2], 1e-9
        )
        assertEquals(start[1] + 5.0, end[1], parameters.forwardAmplitudeMeters)

        // the start is the start position at the carry height
        assertArrayEquals(
            doubleArrayOf(start[0], start[1], start[2] + parameters.carryHeightMeters),
            traj.truthAt(0.0).positionEnu, 0.0
        )
    }

    @Test
    fun endPosition_wholeNumberOfSteps_isExactEndOfPath() {
        val parameters = WalkingParameters(startHeadingRad = PI / 2.0)
        val steps = 10
        val traj = WalkingTrajectory(
            listOf(WalkSegment.Straight(steps * parameters.stepLengthMeters)), parameters
        )
        assertEquals(steps, traj.stepCount)
        val end = traj.truthAt(traj.durationSeconds).positionEnu
        assertEquals(0.0, end[0], 1e-9)
        assertEquals(steps * parameters.stepLengthMeters, end[1], 1e-9)
        assertEquals(parameters.carryHeightMeters, end[2], 1e-9)
    }

    @Test
    fun onlyStops_staysAtStart() {
        val traj = WalkingTrajectory(listOf(WalkSegment.Stop(1.0), WalkSegment.Stop(2.0)))
        assertEquals(3.0, traj.durationSeconds, 0.0)
        assertEquals(0.0, traj.pathLengthMeters, 0.0)
        assertEquals(0, traj.stepCount)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 1.2), traj.truthAt(1.5).positionEnu, 0.0)
        assertFalse(traj.isWalkingAt(1.5))
    }

    @Test
    fun attitude_deviceYMakesBoresightAngleWithWalkingDirection() {
        for (boresight in doubleArrayOf(0.0, Math.toRadians(30.0), -PI / 2.0, 3.0)) {
            val parameters = WalkingParameters(
                boresightYawRad = boresight,
                tiltRad = Math.toRadians(40.0),
                startHeadingRad = Math.toRadians(40.0)
            )
            val traj = WalkingTrajectory(
                listOf(
                    WalkSegment.Straight(3.0), WalkSegment.Turn(-2.0, 1.5),
                    WalkSegment.Straight(2.0), WalkSegment.Turn(4.0, 1.0)
                ),
                parameters
            )
            var headingChange = 0.0
            var t = 0.0
            while (t <= traj.durationSeconds) {
                val truth = traj.truthAt(t)
                val heading = traj.walkingHeadingRadAt(t)
                val y = rotate(truth.attitude, doubleArrayOf(0.0, 1.0, 0.0))
                assertEquals(
                    "t=$t", 0.0,
                    (atan2(y[1], y[0]) - heading - boresight).IEEErem(2.0 * PI), 1e-9
                )
                // the top edge is raised by the tilt and the x axis stays horizontal
                assertEquals(sin(parameters.tiltRad), y[2], 1e-12)
                assertEquals(
                    0.0, rotate(truth.attitude, doubleArrayOf(1.0, 0.0, 0.0))[2], 1e-12
                )
                // the horizontal velocity points along the walking direction
                val v = truth.velocityEnu
                val speed = sqrt(v[0] * v[0] + v[1] * v[1])
                assertEquals(speed * cos(heading), v[0], 1e-12)
                assertEquals(speed * sin(heading), v[1], 1e-12)
                headingChange = maxOf(headingChange, abs(heading - parameters.startHeadingRad))
                t += 0.05
            }
            assertTrue(headingChange > 1.9)
            // the walk ends on an arc of 1 m, up to A_f before its end (frozen gait phase)
            assertEquals(
                parameters.startHeadingRad + 2.0, traj.walkingHeadingRadAt(traj.durationSeconds),
                parameters.forwardAmplitudeMeters + 1e-9
            )
        }
    }

    @Test
    fun attitude_flatDeviceWalkingNorth_isIdentity() {
        val parameters = WalkingParameters(tiltRad = 0.0, startHeadingRad = PI / 2.0)
        val traj = WalkingTrajectory(listOf(WalkSegment.Straight(2.0)), parameters)
        assertArrayEquals(
            doubleArrayOf(1.0, 0.0, 0.0, 0.0), arr(traj.truthAt(0.5).attitude), 1e-12
        )
    }

    @Test
    fun parameters_defaultsAndCopy() {
        val start = doubleArrayOf(1.0, 2.0, 3.0)
        val parameters = WalkingParameters(startPositionEnu = start)
        start[0] = 10.0
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), parameters.startPositionEnu, 0.0)
        assertEquals(1.4, parameters.speedMetersPerSecond, 0.0)
        assertEquals(1.9, parameters.stepFrequencyHz, 0.0)
        assertEquals(1.0, parameters.accelerationSeconds, 0.0)
        assertEquals(0.02, parameters.verticalAmplitudeMeters, 0.0)
        assertEquals(0.01, parameters.forwardAmplitudeMeters, 0.0)
        assertEquals(0.0, parameters.boresightYawRad, 0.0)
        assertEquals(Math.toRadians(30.0), parameters.tiltRad, 0.0)
        assertEquals(1.2, parameters.carryHeightMeters, 0.0)
        assertEquals(0.0, parameters.startHeadingRad, 0.0)
        assertEquals(1.4 / 1.9, parameters.stepLengthMeters, 0.0)
    }

    @Test
    fun invalidArguments_throw() {
        val invalid = listOf<() -> Any>(
            { WalkSegment.Straight(0.0) },
            { WalkSegment.Straight(-1.0) },
            { WalkSegment.Straight(Double.NaN) },
            { WalkSegment.Climb(0.0, 1.0) },
            { WalkSegment.Climb(-1.0, 1.0) },
            { WalkSegment.Climb(Double.NaN, 1.0) },
            { WalkSegment.Climb(5.0, 0.0) },
            { WalkSegment.Climb(5.0, Double.POSITIVE_INFINITY) },
            { WalkSegment.Turn(0.0, 1.0) },
            { WalkSegment.Turn(Double.POSITIVE_INFINITY, 1.0) },
            { WalkSegment.Turn(1.0, 0.0) },
            { WalkSegment.Turn(1.0, -1.0) },
            { WalkSegment.Stop(0.0) },
            { WalkSegment.Stop(-1.0) },
            { WalkSegment.Stop(Double.NaN) },
            { WalkingParameters(speedMetersPerSecond = 0.0) },
            { WalkingParameters(speedMetersPerSecond = -1.0) },
            { WalkingParameters(speedMetersPerSecond = Double.NaN) },
            { WalkingParameters(stepFrequencyHz = 1.49) },
            { WalkingParameters(stepFrequencyHz = 2.21) },
            { WalkingParameters(stepFrequencyHz = Double.NaN) },
            { WalkingParameters(accelerationSeconds = 0.0) },
            { WalkingParameters(accelerationSeconds = -1.0) },
            { WalkingParameters(verticalAmplitudeMeters = -0.01) },
            { WalkingParameters(forwardAmplitudeMeters = -0.01) },
            // step length 1.4 / 1.9 m: A_f 2π / L reaches 1 at about 0.117 m
            { WalkingParameters(forwardAmplitudeMeters = 0.12) },
            { WalkingParameters(boresightYawRad = Double.NaN) },
            { WalkingParameters(tiltRad = PI / 2.0) },
            { WalkingParameters(tiltRad = -2.0) },
            { WalkingParameters(carryHeightMeters = Double.NaN) },
            { WalkingParameters(startHeadingRad = Double.POSITIVE_INFINITY) },
            { WalkingParameters(startPositionEnu = DoubleArray(2)) },
            { WalkingParameters(startPositionEnu = doubleArrayOf(0.0, Double.NaN, 0.0)) },
            { WalkingTrajectory(emptyList()) }
        )
        for ((index, block) in invalid.withIndex()) {
            assertThrows("case $index", IllegalArgumentException::class.java) { block() }
        }
        // limits of the ranges are accepted
        WalkingParameters(stepFrequencyHz = 1.5)
        WalkingParameters(stepFrequencyHz = 2.2)
        WalkingParameters(verticalAmplitudeMeters = 0.0, forwardAmplitudeMeters = 0.0)
        WalkingParameters(forwardAmplitudeMeters = 0.11)
    }

    @Test
    fun climb_heightGainedIsTheRiseAndNothingBeforeOrAfter() {
        val traj = staircase(verticalAmplitude = 0.0)
        val base = START_UP + CARRY_HEIGHT
        assertEquals(base, traj.truthAt(0.0).positionEnu[2], 1e-12)
        // 4 m of level walking take longer than the ramp, so the climb has not started at 2 s
        assertEquals(base, traj.truthAt(2.0).positionEnu[2], 1e-12)
        assertEquals(
            base + STAIRS_RISE, traj.truthAt(traj.durationSeconds).positionEnu[2], 1e-5
        )
        // half way up the stairs the height is half of the rise (the profile is odd around it)
        var t = 0.0
        while (traj.distanceWalkedAt(t) < 4.0 + STAIRS_LENGTH / 2.0) {
            t += 1e-3
        }
        assertEquals(base + STAIRS_RISE / 2.0, traj.truthAt(t).positionEnu[2], 1e-2)
        // monotonic
        var previous = base
        t = 0.0
        while (t <= traj.durationSeconds) {
            val up = traj.truthAt(t).positionEnu[2]
            assertTrue("t=$t", up >= previous - 1e-12)
            previous = up
            t += SAMPLE_PERIOD
        }
    }

    @Test
    fun climb_descendingLosesHeight() {
        val traj = WalkingTrajectory(
            listOf(WalkSegment.Straight(2.0), WalkSegment.Climb(6.0, -3.0)),
            WalkingParameters(verticalAmplitudeMeters = 0.0, carryHeightMeters = 1.0)
        )
        assertEquals(1.0, traj.truthAt(0.0).positionEnu[2], 1e-12)
        assertEquals(-2.0, traj.truthAt(traj.durationSeconds).positionEnu[2], 1e-5)
    }

    @Test
    fun climb_peakVerticalSpeedIsTheSteepestSlopeTimesTheSpeed() {
        val traj = staircase(verticalAmplitude = 0.0, forwardAmplitude = 0.0)
        var peak = 0.0
        var t = 0.0
        while (t <= traj.durationSeconds) {
            val truth = traj.truthAt(t)
            peak = maxOf(peak, truth.velocityEnu[2])
            t += 1e-2
        }
        // slope R / D = 0.5, steepest 1.875 R / D, cruise speed 1.4 m/s
        assertEquals(1.875 * STAIRS_RISE / STAIRS_LENGTH * 1.4, peak, 2e-3)
        // the vertical speed is zero where the climb ends
        assertEquals(0.0, traj.truthAt(traj.durationSeconds).velocityEnu[2], 1e-9)
    }

    @Test
    fun climb_velocityAndAccelerationMatchNumericalDerivatives() {
        val traj = staircase(verticalAmplitude = 0.02)
        var checked = 0
        var maxVertical = 0.0
        forEachSmoothTime(traj) { t ->
            val before = traj.truthAt(t - FD_STEP)
            val after = traj.truthAt(t + FD_STEP)
            val truth = traj.truthAt(t)
            val acceleration = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(
                    "velocity t=$t axis=$i",
                    (after.positionEnu[i] - before.positionEnu[i]) / (2.0 * FD_STEP),
                    truth.velocityEnu[i], VELOCITY_TOLERANCE
                )
                assertEquals(
                    "acceleration t=$t axis=$i",
                    (after.velocityEnu[i] - before.velocityEnu[i]) / (2.0 * FD_STEP),
                    acceleration[i], ACCELERATION_TOLERANCE
                )
            }
            maxVertical = maxOf(maxVertical, abs(truth.velocityEnu[2]))
            checked++
        }
        assertTrue(checked > MIN_CHECKED_SAMPLES / 2)
        assertTrue(maxVertical > 1.0)
    }

    @Test
    fun climb_doesNotChangeHorizontalMotionNorAttitude() {
        val parameters = WalkingParameters(startHeadingRad = 0.4)
        val flat = WalkingTrajectory(
            listOf(WalkSegment.Straight(4.0), WalkSegment.Straight(STAIRS_LENGTH), WalkSegment.Straight(4.0)),
            parameters
        )
        val stairs = WalkingTrajectory(
            listOf(
                WalkSegment.Straight(4.0), WalkSegment.Climb(STAIRS_LENGTH, STAIRS_RISE),
                WalkSegment.Straight(4.0)
            ),
            parameters
        )
        assertEquals(flat.durationSeconds, stairs.durationSeconds, 0.0)
        var t = 0.0
        while (t <= flat.durationSeconds) {
            val a = flat.truthAt(t)
            val b = stairs.truthAt(t)
            assertEquals(a.positionEnu[0], b.positionEnu[0], 1e-12)
            assertEquals(a.positionEnu[1], b.positionEnu[1], 1e-12)
            assertEquals(a.velocityEnu[0], b.velocityEnu[0], 1e-12)
            assertArrayEquals(arr(a.attitude), arr(b.attitude), 1e-12)
            t += 0.05
        }
    }

    @Test
    fun noClimb_heightIsTheCarryHeightPlusTheBounce() {
        val parameters = WalkingParameters(startPositionEnu = doubleArrayOf(0.0, 0.0, 0.5))
        val traj = WalkingTrajectory(listOf(WalkSegment.Straight(10.0)), parameters)
        val k = 2.0 * PI / parameters.stepLengthMeters
        var t = 0.0
        while (t <= traj.durationSeconds) {
            val expected = 0.5 + parameters.carryHeightMeters +
                parameters.verticalAmplitudeMeters * (1.0 - cos(k * traj.distanceWalkedAt(t)))
            assertEquals(expected, traj.truthAt(t).positionEnu[2], 1e-12)
            t += 0.1
        }
    }

    @Test
    fun stepTimes_countEqualsStepCount_andPhaseIsAMultipleOfTwoPi() {
        val traj = mixedWalk()
        val times = traj.stepTimesSeconds()
        assertEquals(traj.stepCount, times.size)
        assertTrue(times.isNotEmpty())
        val length = traj.trueStepLengthMeters
        for ((index, time) in times.withIndex()) {
            assertEquals("step $index", (index + 1) * length, traj.distanceWalkedAt(time), 1e-9)
            if (index > 0) {
                assertTrue(time > times[index - 1])
            }
        }
    }

    @Test
    fun stepTimes_noneDuringStops() {
        val traj = WalkingTrajectory(
            listOf(
                WalkSegment.Straight(5.0), WalkSegment.Stop(STOP_SECONDS),
                WalkSegment.Straight(5.0)
            )
        )
        val times = traj.stepTimesSeconds()
        assertEquals(traj.stepCount, times.size)
        for (time in times) {
            assertTrue("t=$time", traj.isWalkingAt(time - 1e-6) || traj.isWalkingAt(time + 1e-6))
        }
        // the gap around the stop is at least its duration
        var maxGap = 0.0
        for (i in 1 until times.size) {
            maxGap = maxOf(maxGap, times[i] - times[i - 1])
        }
        assertTrue(maxGap >= STOP_SECONDS)
    }

    @Test
    fun stepTimes_cruiseIntervalMatchesStepFrequency() {
        val traj = WalkingTrajectory(listOf(WalkSegment.Straight(30.0)))
        val times = traj.stepTimesSeconds()
        val parameters = traj.parameters
        // well inside the cruise
        val middle = times.size / 2
        assertEquals(
            1.0 / parameters.stepFrequencyHz, times[middle + 1] - times[middle], 1e-9
        )
    }

    @Test
    fun trueStepLength_isSpeedOverStepFrequency() {
        val traj = WalkingTrajectory(listOf(WalkSegment.Straight(5.0)))
        assertEquals(1.4 / 1.9, traj.trueStepLengthMeters, 1e-12)
    }

    @Test
    fun walkingHeadingNed_isCompassHeadingOfTheWalkingDirection() {
        val east = WalkingTrajectory(listOf(WalkSegment.Straight(5.0)))
        assertEquals(PI / 2.0, east.walkingHeadingNedRadAt(1.0), 1e-12)
        val north = WalkingTrajectory(
            listOf(WalkSegment.Straight(5.0)), WalkingParameters(startHeadingRad = PI / 2.0)
        )
        assertEquals(0.0, north.walkingHeadingNedRadAt(1.0), 1e-12)
        val turned = WalkingTrajectory(
            listOf(WalkSegment.Straight(2.0), WalkSegment.Turn(PI, 1.0))
        )
        // heading east -> west after a left turn of 180 deg: wrapped to (-pi, pi]
        val end = turned.walkingHeadingNedRadAt(turned.durationSeconds)
        // the along-track oscillation puts the end slightly before the end of the arc
        assertEquals(-PI / 2.0, end, 0.01)
        assertTrue(end > -PI && end <= PI)
    }

    @Test
    fun withBoresightAndTilt_setsParametersAndKeepsTheRest() {
        val base = WalkingParameters(speedMetersPerSecond = 1.2, startHeadingRad = 0.4)
        val traj = WalkingTrajectory.withBoresightAndTilt(
            listOf(WalkSegment.Straight(5.0)), 0.5, Math.toRadians(10.0), base
        )
        assertEquals(0.5, traj.parameters.boresightYawRad, 0.0)
        assertEquals(Math.toRadians(10.0), traj.parameters.tiltRad, 0.0)
        assertEquals(1.2, traj.parameters.speedMetersPerSecond, 0.0)
        assertEquals(0.4, traj.parameters.startHeadingRad, 0.0)
    }

    @Test
    fun withBoresightAndTilt_attitudeDiffersFromDefaultByTheBoresightYaw() {
        val segments = listOf(WalkSegment.Straight(5.0))
        val plain = WalkingTrajectory(segments)
        val variant = WalkingTrajectory.withBoresightAndTilt(segments, 0.5, plain.parameters.tiltRad)
        val d = mul(arr(variant.truthAt(1.0).attitude), conj(arr(plain.truthAt(1.0).attitude)))
        // pure rotation about the ENU up axis of 0.5 rad (same tilt)
        assertEquals(cos(0.25), abs(d[0]), 1e-12)
        assertEquals(sin(0.25), abs(d[3]), 1e-12)
    }

    @Test
    fun withBoresightAndTilt_invalidTilt_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            WalkingTrajectory.withBoresightAndTilt(listOf(WalkSegment.Straight(5.0)), 0.0, PI)
        }
    }

    /**
     * Walk with a 4 m level run, a flight of stairs of [STAIRS_LENGTH] m horizontally that climbs
     * [STAIRS_RISE] m (mean slope 0.5, about 26.6°) and a 4 m level run, all at the default
     * cruise speed of 1.4 m/s.
     */
    private fun staircase(verticalAmplitude: Double, forwardAmplitude: Double = 0.01) = WalkingTrajectory(
        listOf(
            WalkSegment.Straight(4.0),
            WalkSegment.Climb(STAIRS_LENGTH, STAIRS_RISE),
            WalkSegment.Straight(4.0)
        ),
        WalkingParameters(
            verticalAmplitudeMeters = verticalAmplitude,
            forwardAmplitudeMeters = forwardAmplitude,
            carryHeightMeters = CARRY_HEIGHT,
            startPositionEnu = doubleArrayOf(0.0, 0.0, START_UP)
        )
    )

    /**
     * Walk with straights, arcs to both sides, stops (one of them inside a turn) and a block too
     * short to reach the cruise speed, started away from the origin with a boresight yaw.
     */
    private fun mixedWalk() = WalkingTrajectory(
        listOf(
            WalkSegment.Straight(5.0),
            WalkSegment.Turn(PI / 2.0, 1.5),
            WalkSegment.Stop(2.0),
            WalkSegment.Turn(-PI / 3.0, 2.0),
            WalkSegment.Straight(3.0),
            WalkSegment.Stop(1.0),
            WalkSegment.Straight(0.8)
        ),
        WalkingParameters(
            boresightYawRad = 0.3,
            startHeadingRad = 0.7,
            startPositionEnu = doubleArrayOf(1.0, -2.0, 0.5)
        )
    )

    /**
     * Calls [block] at many times of [traj], skipping those where the finite difference would
     * straddle the start or the end of an arc: the curvature jumps there, so the acceleration and
     * the angular rate are discontinuous (documented limit of the model).
     */
    private fun forEachSmoothTime(traj: WalkingTrajectory, block: (Double) -> Unit) {
        var t = FD_STEP
        while (t < traj.durationSeconds - FD_STEP) {
            // sign of the yaw rate: left arc, right arc or no turn
            val turnBefore = sign(traj.angularRateDevice(t - 2.0 * FD_STEP)[2])
            val turnAfter = sign(traj.angularRateDevice(t + 2.0 * FD_STEP)[2])
            if (turnBefore == turnAfter) {
                block(t)
            }
            t += SAMPLE_PERIOD
        }
    }

    private fun arr(q: Quaternion) = doubleArrayOf(q.a, q.b, q.c, q.d)

    private fun mul(p: DoubleArray, q: DoubleArray) = doubleArrayOf(
        p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
        p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
        p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
        p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]
    )

    private fun conj(q: DoubleArray) = doubleArrayOf(q[0], -q[1], -q[2], -q[3])

    /** Rotates a device-frame vector to ENU with a device-to-ENU quaternion. */
    private fun rotate(q: Quaternion, v: DoubleArray): DoubleArray {
        val r = mul(mul(arr(q), doubleArrayOf(0.0, v[0], v[1], v[2])), conj(arr(q)))
        return doubleArrayOf(r[1], r[2], r[3])
    }

    /** Body rate from central finite difference: 2 * vec(q(t-h)^-1 ⊗ q(t+h)) / (2h). */
    private fun finiteDifferenceRate(traj: Trajectory, t: Double, h: Double): DoubleArray {
        val qa = arr(traj.truthAt(t - h).attitude)
        val qb = arr(traj.truthAt(t + h).attitude)
        val d = mul(conj(qa), qb)
        val sign = if (d[0] < 0.0) -1.0 else 1.0
        return DoubleArray(3) { 2.0 * sign * d[it + 1] / (2.0 * h) }
    }

    private fun assertUnit(q: Quaternion) {
        val n = sqrt(q.a * q.a + q.b * q.b + q.c * q.c + q.d * q.d)
        assertEquals(1.0, n, 1e-12)
    }

    private companion object {
        /** Horizontal length of the flight of stairs, in meters. */
        const val STAIRS_LENGTH = 6.0

        /** Height climbed by the flight of stairs, in meters. */
        const val STAIRS_RISE = 3.0

        /** Height of the floor at the start of the stairs walk, in meters. */
        const val START_UP = 0.3

        /** Carry height of the stairs walk, in meters. */
        const val CARRY_HEIGHT = 1.1

        /** Half step of the central finite differences, in seconds. */
        const val FD_STEP = 1e-4

        /**
         * Period, in seconds, of the times at which the derivatives are checked. It is not a
         * divisor of the step period, so the samples cover all the gait phases.
         */
        const val SAMPLE_PERIOD = 0.0137

        /**
         * Tolerance of the velocity in m/s. The central difference has an error of
         * `h² · jerk / 6`, with a jerk of about `A_v (2π f)³ ≈ 34 m/s³`: under 1e-7 m/s.
         */
        const val VELOCITY_TOLERANCE = 1e-6

        /**
         * Tolerance of the acceleration in m/s². The central difference has an error of
         * `h² / 6` times the derivative of the jerk, about `A_v (2π f)⁴ ≈ 400 m/s⁴`: under
         * 1e-6 m/s².
         */
        const val ACCELERATION_TOLERANCE = 1e-5

        /** Tolerance of the angular rate in rad/s (same reasoning as the velocity). */
        const val RATE_TOLERANCE = 1e-6

        /** Lower bound of the number of times checked by the derivative tests. */
        const val MIN_CHECKED_SAMPLES = 1000

        /** Time in seconds, inside the cruise, at which the cruise tests start. */
        const val CRUISE_START = 2.0

        /** Length in seconds of the window in which the zero crossings are counted. */
        const val CRUISE_WINDOW = 20.0

        /** Sampling period in seconds used to count zero crossings. */
        const val CRUISE_SAMPLE_PERIOD = 1e-3

        /** Time at rest in the stop test, in seconds. */
        const val STOP_SECONDS = 3.0
    }
}
