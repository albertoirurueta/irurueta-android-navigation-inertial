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
import org.junit.Assert.assertThrows
import org.junit.Test
import kotlin.math.PI
import kotlin.math.sqrt

class TrajectoriesTest {

    @Test
    fun quaternionConvention_matchesLibraryAxisAngle() {
        val traj = Trajectories.staticYaw(90.0)
        val q = traj.truthAt(0.0).attitude
        val expected = Quaternion(doubleArrayOf(0.0, 0.0, 1.0), PI / 2.0)
        assertEquals(expected.a, q.a, 1e-12)
        assertEquals(expected.b, q.b, 1e-12)
        assertEquals(expected.c, q.c, 1e-12)
        assertEquals(expected.d, q.d, 1e-12)
    }

    @Test
    fun staticFlat_isIdentityAndAtRest() {
        val traj = Trajectories.staticFlat(5.0)
        assertEquals(5.0, traj.durationSeconds, 0.0)
        val truth = traj.truthAt(2.0)
        assertEquals(1.0, truth.attitude.a, 0.0)
        assertEquals(0.0, truth.attitude.b, 0.0)
        assertEquals(0.0, truth.positionEnu[2], 0.0)
        assertEquals(0.0, truth.velocityEnu[0], 0.0)
        assertEquals(0.0, traj.angularRateDevice(1.0)[0], 0.0)
        assertEquals(0.0, traj.accelerationEnu(1.0)[0], 0.0)
    }

    @Test
    fun staticUprightPortrait_deviceYPointsUp() {
        val q = Trajectories.staticUprightPortrait().truthAt(0.0).attitude
        val up = rotate(q, doubleArrayOf(0.0, 1.0, 0.0))
        assertEquals(0.0, up[0], 1e-12)
        assertEquals(0.0, up[1], 1e-12)
        assertEquals(1.0, up[2], 1e-12)
        assertUnit(q)
    }

    @Test
    fun staticYaw_rotatesEastAxisTowardsNorth() {
        val q = Trajectories.staticYaw(90.0).truthAt(0.0).attitude
        val x = rotate(q, doubleArrayOf(1.0, 0.0, 0.0))
        assertEquals(0.0, x[0], 1e-12)
        assertEquals(1.0, x[1], 1e-12)
        assertEquals(0.0, x[2], 1e-12)
    }

    @Test
    fun rotationAboutBodyAxis_rateMatchesFiniteDifference() {
        val start = Trajectories.staticAt(
            Quaternion(0.8, 0.3, -0.4, 0.2).also { it.normalize() }
        ).truthAt(0.0).attitude
        for (axis in listOf(
            doubleArrayOf(1.0, 0.0, 0.0),
            doubleArrayOf(0.0, 1.0, 0.0),
            doubleArrayOf(0.0, 0.0, 1.0),
            doubleArrayOf(1.0, 2.0, -3.0)
        )) {
            val traj = Trajectories.rotationAboutBodyAxis(axis, 1.7, start, 4.0)
            assertRateMatches(traj, 1e-7)
            val n = sqrt(axis.sumOf { it * it })
            val rate = traj.angularRateDevice(1.0)
            for (i in 0..2) {
                assertEquals(1.7 * axis[i] / n, rate[i], 1e-12)
            }
        }
    }

    @Test
    fun rotationAboutBodyAxis_rotatesBodyAxisIntoRightMultipliedAttitude() {
        val start = Trajectories.staticYaw(90.0).truthAt(0.0).attitude
        val traj = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 0.0, 1.0), PI / 2.0, start, 2.0
        )
        // yaw 90 + 90 deg/s * 1 s = yaw 180: device x points west
        val x = rotate(traj.truthAt(1.0).attitude, doubleArrayOf(1.0, 0.0, 0.0))
        assertEquals(-1.0, x[0], 1e-12)
        assertEquals(0.0, x[1], 1e-12)
    }

    @Test
    fun rotationAboutBodyAxis_invalidAxis_throws() {
        val q = Quaternion(1.0, 0.0, 0.0, 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.rotationAboutBodyAxis(doubleArrayOf(0.0, 0.0, 0.0), 1.0, q, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.rotationAboutBodyAxis(doubleArrayOf(1.0, 0.0), 1.0, q, 1.0)
        }
    }

    @Test
    fun slowTranslationAndReturn_velocityAndAccelerationAreDerivatives() {
        val traj = Trajectories.slowTranslationAndReturn(0.5, 4.0)
        assertEquals(4.0, traj.durationSeconds, 0.0)
        val h = 1e-5
        var t = 0.3
        while (t < 3.7) {
            val p1 = traj.truthAt(t - h)
            val p2 = traj.truthAt(t + h)
            val v = traj.truthAt(t).velocityEnu
            assertEquals(v[0], (p2.positionEnu[0] - p1.positionEnu[0]) / (2.0 * h), 1e-7)
            val a = traj.accelerationEnu(t)
            assertEquals(a[0], (p2.velocityEnu[0] - p1.velocityEnu[0]) / (2.0 * h), 1e-6)
            t += 0.31
        }
    }

    @Test
    fun slowTranslationAndReturn_returnsToOriginWithZeroVelocity() {
        val traj = Trajectories.slowTranslationAndReturn(0.5, 4.0)
        for (t in listOf(0.0, 4.0)) {
            val s = traj.truthAt(t)
            assertEquals(0.0, s.positionEnu[0], 1e-12)
            assertEquals(0.0, s.velocityEnu[0], 1e-12)
        }
        assertEquals(0.5, traj.truthAt(2.0).positionEnu[0], 1e-12)
        assertEquals(0.0, traj.angularRateDevice(1.0)[2], 0.0)
    }

    @Test
    fun slowTranslationAndReturn_invalidPeriod_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.slowTranslationAndReturn(0.5, 0.0)
        }
    }

    @Test
    fun slowTranslationAndReturn_startAttitude_isHonouredWithSameEnuMotion() {
        val attitude = Trajectories.staticUprightPortrait().truthAt(0.0).attitude
        val flat = Trajectories.slowTranslationAndReturn(0.5, 4.0)
        val traj = Trajectories.slowTranslationAndReturn(0.5, 4.0, attitude)
        assertEquals(4.0, traj.durationSeconds, 0.0)
        for (t in listOf(0.0, 0.7, 2.0, 3.1, 4.0)) {
            val expected = flat.truthAt(t)
            val truth = traj.truthAt(t)
            assertQuaternionEquals(attitude, truth.attitude, 0.0)
            assertQuaternionEquals(Quaternion(1.0, 0.0, 0.0, 0.0), expected.attitude, 0.0)
            assertArrayEquals(expected.positionEnu, truth.positionEnu, 0.0)
            assertArrayEquals(expected.velocityEnu, truth.velocityEnu, 0.0)
            assertArrayEquals(flat.accelerationEnu(t), traj.accelerationEnu(t), 0.0)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), traj.angularRateDevice(t), 0.0)
        }
    }

    @Test
    fun slowTranslationAndReturn_startAttitude_isNotAliased() {
        val attitude = Trajectories.staticYaw(90.0).truthAt(0.0).attitude
        val expected = Quaternion(attitude.a, attitude.b, attitude.c, attitude.d)
        val traj = Trajectories.slowTranslationAndReturn(0.5, 4.0, attitude)
        // neither later changes of the argument nor of a returned state alter the trajectory
        attitude.a = 1.0
        attitude.d = 0.0
        traj.truthAt(1.0).attitude.a = 0.0
        assertQuaternionEquals(expected, traj.truthAt(1.0).attitude, 0.0)
    }

    @Test
    fun translationWithRotation_velocityAndAccelerationAreDerivatives() {
        val traj = newTranslationWithRotation()
        assertEquals(TRANSLATION_ROTATION_DURATION, traj.durationSeconds, 0.0)
        val h = 1e-5
        var t = 0.3
        while (t < TRANSLATION_ROTATION_DURATION - 0.3) {
            val p1 = traj.truthAt(t - h)
            val p2 = traj.truthAt(t + h)
            val v = traj.truthAt(t).velocityEnu
            val a = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(v[i], (p2.positionEnu[i] - p1.positionEnu[i]) / (2.0 * h), 1e-7)
                assertEquals(a[i], (p2.velocityEnu[i] - p1.velocityEnu[i]) / (2.0 * h), 1e-6)
            }
            t += 0.31
        }
    }

    @Test
    fun translationWithRotation_movesOnTheThreeAxes() {
        val traj = newTranslationWithRotation()
        // each axis peaks at its amplitude at half its period
        for (i in 0..2) {
            val peak = traj.truthAt(PERIODS[i] / 2.0)
            assertEquals(AMPLITUDES[i], peak.positionEnu[i], 1e-12)
            assertEquals(0.0, peak.velocityEnu[i], 1e-12)
            val w = 2.0 * PI / PERIODS[i]
            assertEquals(AMPLITUDES[i] / 2.0 * w * w, traj.accelerationEnu(0.0)[i], 1e-12)
        }
    }

    @Test
    fun translationWithRotation_startsAtOriginAtRestAndReturns() {
        val traj = newTranslationWithRotation()
        val start = traj.truthAt(0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), start.positionEnu, 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), start.velocityEnu, 0.0)
        // 12 s is a common multiple of the three periods
        val end = traj.truthAt(TRANSLATION_ROTATION_DURATION)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), end.positionEnu, 1e-12)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), end.velocityEnu, 1e-12)
    }

    @Test
    fun translationWithRotation_rateMatchesFiniteDifferenceOfAttitude() {
        val traj = newTranslationWithRotation()
        assertRateMatches(traj, 1e-7)
        val n = sqrt(ROTATION_AXIS.sumOf { it * it })
        for (t in listOf(0.0, 1.0, 7.3)) {
            val rate = traj.angularRateDevice(t)
            for (i in 0..2) {
                assertEquals(ROTATION_RATE * ROTATION_AXIS[i] / n, rate[i], 1e-12)
            }
        }
    }

    @Test
    fun translationWithRotation_startAttitude_isHonoured() {
        val start = newStartAttitude()
        val traj = newTranslationWithRotation()
        assertQuaternionEquals(start, traj.truthAt(0.0).attitude, 1e-12)

        // same attitude as the pure rotation from the same start: q(t) = q0 ⊗ exp(ω t)
        val rotation = Trajectories.rotationAboutBodyAxis(
            ROTATION_AXIS, ROTATION_RATE, start, TRANSLATION_ROTATION_DURATION
        )
        for (t in listOf(0.4, 3.3, 9.9)) {
            assertQuaternionEquals(rotation.truthAt(t).attitude, traj.truthAt(t).attitude, 1e-12)
        }
    }

    @Test
    fun translationWithRotation_defaults_startFlatAndLastDefaultDuration() {
        val traj = Trajectories.translationWithRotation(
            AMPLITUDES, PERIODS, doubleArrayOf(0.0, 0.0, 1.0), PI / 2.0
        )
        assertEquals(Trajectories.DEFAULT_DURATION_SECONDS, traj.durationSeconds, 0.0)
        assertQuaternionEquals(Quaternion(1.0, 0.0, 0.0, 0.0), traj.truthAt(0.0).attitude, 0.0)
        // 90 deg/s about device z for 1 s from flat: device x points north
        val x = rotate(traj.truthAt(1.0).attitude, doubleArrayOf(1.0, 0.0, 0.0))
        assertEquals(0.0, x[0], 1e-12)
        assertEquals(1.0, x[1], 1e-12)
        assertEquals(0.0, x[2], 1e-12)
    }

    @Test
    fun translationWithRotation_invalidArguments_throw() {
        val axis = doubleArrayOf(0.0, 0.0, 1.0)
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(doubleArrayOf(0.1, 0.2), PERIODS, axis, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(AMPLITUDES, doubleArrayOf(4.0, 6.0), axis, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(
                AMPLITUDES, doubleArrayOf(4.0, 0.0, 3.0), axis, 1.0
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(
                AMPLITUDES, doubleArrayOf(4.0, 6.0, -3.0), axis, 1.0
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(AMPLITUDES, PERIODS, doubleArrayOf(1.0, 0.0), 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.translationWithRotation(
                AMPLITUDES, PERIODS, doubleArrayOf(0.0, 0.0, 0.0), 1.0
            )
        }
    }

    @Test
    fun handHeldTremor_rateMatchesFiniteDifferenceAndUnitQuaternion() {
        val start = Trajectories.staticYaw(40.0).truthAt(0.0).attitude
        val traj = Trajectories.handHeldTremor(7L, 0.05, 8.0, start, 5.0)
        assertRateMatches(traj, 1e-6)
    }

    @Test
    fun handHeldTremor_hasNoTranslationAndIsDeterministic() {
        val a = Trajectories.handHeldTremor(3L, 0.02, 6.0)
        val b = Trajectories.handHeldTremor(3L, 0.02, 6.0)
        val c = Trajectories.handHeldTremor(4L, 0.02, 6.0)
        for (t in listOf(0.0, 1.3, 4.2)) {
            val sa = a.truthAt(t)
            assertEquals(0.0, sa.positionEnu[0], 0.0)
            assertEquals(0.0, a.accelerationEnu(t)[2], 0.0)
            assertEquals(sa.attitude.b, b.truthAt(t).attitude.b, 0.0)
        }
        assert(a.truthAt(1.3).attitude.b != c.truthAt(1.3).attitude.b)
    }

    @Test
    fun moveAndStop_velocityAndAccelerationAreDerivatives() {
        val traj = newMoveAndStop()
        assertEquals(MOVE_DURATION, traj.durationSeconds, 0.0)
        val h = 1e-5
        var t = 0.1
        while (t < MOVE_DURATION - 0.1) {
            val p1 = traj.truthAt(t - h)
            val p2 = traj.truthAt(t + h)
            val v = traj.truthAt(t).velocityEnu
            val a = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(v[i], (p2.positionEnu[i] - p1.positionEnu[i]) / (2.0 * h), 1e-7)
                assertEquals(a[i], (p2.velocityEnu[i] - p1.velocityEnu[i]) / (2.0 * h), 1e-6)
            }
            t += 0.0937
        }
    }

    @Test
    fun moveAndStop_restsMovesTheDistanceAndStops() {
        val traj = newMoveAndStop()
        val zero = doubleArrayOf(0.0, 0.0, 0.0)
        // unit vector of MOVE_DIRECTION = [1, 2, -2] is [1, 2, -2] / 3
        val third = MOVE_DISTANCE / 3.0
        val end = doubleArrayOf(third, 2.0 * third, -2.0 * third)

        for (t in listOf(0.0, 0.5, MOVE_REST)) {
            assertArrayEquals(zero, traj.truthAt(t).positionEnu, 0.0)
            assertArrayEquals(zero, traj.truthAt(t).velocityEnu, 0.0)
            assertArrayEquals(zero, traj.accelerationEnu(t), 0.0)
        }
        for (t in listOf(MOVE_REST + MOVE_SECONDS, 4.0, MOVE_DURATION)) {
            assertArrayEquals(end, traj.truthAt(t).positionEnu, 1e-12)
            assertArrayEquals(zero, traj.truthAt(t).velocityEnu, 1e-12)
            assertArrayEquals(zero, traj.accelerationEnu(t), 1e-12)
        }

        // half the distance at the middle of the move, at the peak speed 2 D / T
        val middle = traj.truthAt(MOVE_REST + MOVE_SECONDS / 2.0)
        assertEquals(MOVE_DISTANCE / 2.0, norm(middle.positionEnu), 1e-12)
        assertEquals(2.0 * MOVE_DISTANCE / MOVE_SECONDS, norm(middle.velocityEnu), 1e-12)
        // peak acceleration 2π D / T² a quarter of the way through
        assertEquals(
            2.0 * PI * MOVE_DISTANCE / (MOVE_SECONDS * MOVE_SECONDS),
            norm(traj.accelerationEnu(MOVE_REST + MOVE_SECONDS / 4.0)),
            1e-12
        )
    }

    @Test
    fun moveAndStop_defaults_moveEastFlatFromTheStart() {
        val traj = Trajectories.moveAndStop(0.5, 2.0)
        assertEquals(Trajectories.DEFAULT_DURATION_SECONDS, traj.durationSeconds, 0.0)
        assertArrayEquals(doubleArrayOf(0.25, 0.0, 0.0), traj.truthAt(1.0).positionEnu, 1e-12)
        assertArrayEquals(doubleArrayOf(0.5, 0.0, 0.0), traj.truthAt(10.0).positionEnu, 1e-12)
        assertQuaternionEquals(Quaternion(1.0, 0.0, 0.0, 0.0), traj.truthAt(1.0).attitude, 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), traj.angularRateDevice(1.0), 0.0)
    }

    @Test
    fun moveAndStop_orientation_providesAttitudeAndRateOnly() {
        val tremor = Trajectories.handHeldTremor(5L, 0.03, 6.0, newStartAttitude(), MOVE_DURATION)
        val flat = newMoveAndStop()
        val traj = Trajectories.moveAndStop(
            MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST, MOVE_DURATION, MOVE_DIRECTION, tremor
        )
        for (t in listOf(0.0, 0.8, 1.7, 3.3, MOVE_DURATION)) {
            assertQuaternionEquals(tremor.truthAt(t).attitude, traj.truthAt(t).attitude, 0.0)
            assertArrayEquals(tremor.angularRateDevice(t), traj.angularRateDevice(t), 0.0)
            assertArrayEquals(flat.truthAt(t).positionEnu, traj.truthAt(t).positionEnu, 0.0)
            assertArrayEquals(flat.truthAt(t).velocityEnu, traj.truthAt(t).velocityEnu, 0.0)
            assertArrayEquals(flat.accelerationEnu(t), traj.accelerationEnu(t), 0.0)
        }
        assertRateMatches(traj, 1e-6)
    }

    @Test
    fun moveAndStop_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.moveAndStop(0.5, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.moveAndStop(0.5, 1.0, restSeconds = -0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.moveAndStop(0.5, 1.0, restSeconds = 2.0, duration = 2.5)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.moveAndStop(0.5, 1.0, directionEnu = doubleArrayOf(1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.moveAndStop(0.5, 1.0, directionEnu = doubleArrayOf(0.0, 0.0, 0.0))
        }
    }

    @Test
    fun lShapedMove_isContinuousAndMatchesAnalyticPath() {
        val path = newLShape()
        assertEquals(PATH_LEG_1 + PATH_LEG_2, path.pathLengthMeters, 0.0)
        assertEquals(sqrt(PATH_LEG_1 * PATH_LEG_1 + PATH_LEG_2 * PATH_LEG_2), path.distanceMeters, 1e-12)
        assertArrayEquals(doubleArrayOf(PATH_LEG_1, PATH_LEG_2, 0.0), path.displacementEnu, 1e-12)
        assertPathTruth(path)
        // the corner is reached at rest, at the end of the first leg
        val cornerTime = PATH_REST + PATH_MOVE * PATH_LEG_1 / (PATH_LEG_1 + PATH_LEG_2)
        val corner = path.trajectory.truthAt(cornerTime)
        assertArrayEquals(doubleArrayOf(PATH_LEG_1, 0.0, 0.0), corner.positionEnu, 1e-12)
        assertArrayEquals(ZERO, corner.velocityEnu, 1e-12)
        // both legs are perpendicular
        val v1 = path.trajectory.truthAt(PATH_REST + 0.1).velocityEnu
        val v2 = path.trajectory.truthAt(PATH_REST + PATH_MOVE - 0.1).velocityEnu
        assertEquals(0.0, v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2], 1e-12)
    }

    @Test
    fun lShapedMove_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(0.0, 1.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, -1.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 1.0, restSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 1.0, restSeconds = 2.0, duration = 2.5)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 1.0, secondDirectionEnu = doubleArrayOf(1.0, 1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 1.0, firstDirectionEnu = doubleArrayOf(1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.lShapedMove(1.0, 1.0, 1.0, firstDirectionEnu = doubleArrayOf(0.0, 0.0, 0.0))
        }
    }

    @Test
    fun circularArc_isContinuousAndMatchesAnalyticPath() {
        val path = newArc()
        assertEquals(ARC_RADIUS * ARC_ANGLE, path.pathLengthMeters, 1e-12)
        // quarter turn to the left from heading east: ends at (R, R)
        assertArrayEquals(
            doubleArrayOf(ARC_RADIUS, ARC_RADIUS, 0.0), path.displacementEnu, 1e-12
        )
        assertEquals(ARC_RADIUS * sqrt(2.0), path.distanceMeters, 1e-12)
        assertPathTruth(path)
        // every point is at the radius from the centre (0, R)
        var t = 0.0
        while (t <= PATH_DURATION) {
            val p = path.trajectory.truthAt(t).positionEnu
            assertEquals(ARC_RADIUS, sqrt(p[0] * p[0] + (p[1] - ARC_RADIUS) * (p[1] - ARC_RADIUS)), 1e-12)
            assertEquals(0.0, p[2], 0.0)
            t += 0.11
        }
        // centripetal acceleration v^2 / R at the middle of the move
        val middle = PATH_REST + PATH_MOVE / 2.0
        val speed = norm(path.trajectory.truthAt(middle).velocityEnu)
        val a = path.trajectory.accelerationEnu(middle)
        assertEquals(speed * speed / ARC_RADIUS, norm(a), 1e-9)
    }

    @Test
    fun circularArc_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(0.0, 1.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 0.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 1.0, restSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 1.0, restSeconds = 2.0, duration = 2.5)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 1.0, directionEnu = doubleArrayOf(0.0, 0.0, 1.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 1.0, directionEnu = doubleArrayOf(1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.circularArc(1.0, 1.0, 1.0, directionEnu = doubleArrayOf(0.0, 0.0, 0.0))
        }
    }

    @Test
    fun outAndBack_isContinuousAndReturnsToTheStart() {
        val path = newOutAndBack()
        assertEquals(2.0 * PATH_LEG_1, path.pathLengthMeters, 0.0)
        assertEquals(0.0, path.distanceMeters, 0.0)
        assertArrayEquals(ZERO, path.displacementEnu, 0.0)
        assertPathTruth(path)
        // turns back at the leg length, at rest, at the middle of the move
        val turn = path.trajectory.truthAt(PATH_REST + PATH_MOVE / 2.0)
        assertArrayEquals(doubleArrayOf(PATH_LEG_1, 0.0, 0.0), turn.positionEnu, 1e-12)
        assertArrayEquals(ZERO, turn.velocityEnu, 1e-12)
    }

    @Test
    fun outAndBack_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(0.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(1.0, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(1.0, 1.0, restSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(1.0, 1.0, restSeconds = 2.0, duration = 2.5)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(1.0, 1.0, directionEnu = doubleArrayOf(1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Trajectories.outAndBack(1.0, 1.0, directionEnu = doubleArrayOf(0.0, 0.0, 0.0))
        }
    }

    @Test
    fun pathTrajectories_orientation_providesAttitudeAndRateOnly() {
        val orientation = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 0.0, 1.0), 0.5, Quaternion(1.0, 0.0, 0.0, 0.0), PATH_DURATION
        )
        val path = Trajectories.outAndBack(
            PATH_LEG_1, PATH_MOVE, PATH_REST, PATH_DURATION, orientation = orientation
        )
        val t = 2.0
        assertEquals(orientation.truthAt(t).attitude.d, path.trajectory.truthAt(t).attitude.d, 0.0)
        assertArrayEquals(
            orientation.angularRateDevice(t), path.trajectory.angularRateDevice(t), 0.0
        )
    }

    private fun newLShape() = Trajectories.lShapedMove(
        PATH_LEG_1, PATH_LEG_2, PATH_MOVE, PATH_REST, PATH_DURATION
    )

    private fun newArc() = Trajectories.circularArc(
        ARC_RADIUS, ARC_ANGLE, PATH_MOVE, PATH_REST, PATH_DURATION
    )

    private fun newOutAndBack() = Trajectories.outAndBack(
        PATH_LEG_1, PATH_MOVE, PATH_REST, PATH_DURATION
    )

    /**
     * Checks continuity (velocity and acceleration are derivatives of position and velocity, with
     * no jump), rests at both ends and the analytic path length and displacement against the
     * numerical integration of the truth velocity.
     */
    private fun assertPathTruth(path: PathTrajectory) {
        val traj = path.trajectory
        assertEquals(PATH_DURATION, traj.durationSeconds, 0.0)
        val h = 1e-5
        var t = 0.05
        while (t < PATH_DURATION - 0.05) {
            val p1 = traj.truthAt(t - h)
            val p2 = traj.truthAt(t + h)
            val v = traj.truthAt(t).velocityEnu
            val a = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(v[i], (p2.positionEnu[i] - p1.positionEnu[i]) / (2.0 * h), 1e-6)
                assertEquals(a[i], (p2.velocityEnu[i] - p1.velocityEnu[i]) / (2.0 * h), 1e-5)
            }
            t += 0.0713
        }

        // rests at both ends
        for (time in listOf(0.0, PATH_REST / 2.0, PATH_REST)) {
            assertArrayEquals(ZERO, traj.truthAt(time).positionEnu, 0.0)
            assertArrayEquals(ZERO, traj.truthAt(time).velocityEnu, 1e-12)
            assertArrayEquals(ZERO, traj.accelerationEnu(time), 1e-12)
        }
        for (time in listOf(PATH_REST + PATH_MOVE, PATH_DURATION - 0.5, PATH_DURATION)) {
            assertArrayEquals(path.displacementEnu, traj.truthAt(time).positionEnu, 1e-9)
            assertArrayEquals(ZERO, traj.truthAt(time).velocityEnu, 1e-9)
            assertArrayEquals(ZERO, traj.accelerationEnu(time), 1e-9)
        }

        // path length from numerical integration of |v| (trapezoidal rule)
        val dt = 1e-4
        var length = 0.0
        var previous = norm(traj.truthAt(0.0).velocityEnu)
        var k = 1
        while (k * dt <= PATH_DURATION) {
            val speed = norm(traj.truthAt(k * dt).velocityEnu)
            length += 0.5 * (previous + speed) * dt
            previous = speed
            k++
        }
        assertEquals(path.pathLengthMeters, length, 1e-6)
    }

    private fun newMoveAndStop() = Trajectories.moveAndStop(
        MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST, MOVE_DURATION, MOVE_DIRECTION
    )

    private fun norm(v: DoubleArray) = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

    private fun newStartAttitude() = Quaternion(0.8, 0.3, -0.4, 0.2).also { it.normalize() }

    private fun newTranslationWithRotation() = Trajectories.translationWithRotation(
        AMPLITUDES, PERIODS, ROTATION_AXIS, ROTATION_RATE, newStartAttitude(),
        TRANSLATION_ROTATION_DURATION
    )

    private fun assertQuaternionEquals(expected: Quaternion, actual: Quaternion, tol: Double) {
        assertArrayEquals(arr(expected), arr(actual), tol)
    }

    private fun arr(q: Quaternion) = doubleArrayOf(q.a, q.b, q.c, q.d)

    private fun mul(p: DoubleArray, q: DoubleArray) = doubleArrayOf(
        p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
        p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
        p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
        p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]
    )

    private fun conj(q: DoubleArray) = doubleArrayOf(q[0], -q[1], -q[2], -q[3])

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

    private fun assertRateMatches(traj: Trajectory, tol: Double) {
        var t = 0.5
        while (t < traj.durationSeconds - 0.5) {
            val fd = finiteDifferenceRate(traj, t, 1e-5)
            val rate = traj.angularRateDevice(t)
            for (i in 0..2) {
                assertEquals(rate[i], fd[i], tol)
            }
            assertUnit(traj.truthAt(t).attitude)
            t += 0.37
        }
    }

    private companion object {
        /** First leg of the L-shape and leg of the out-and-back, in meters. */
        const val PATH_LEG_1 = 0.8

        /** Second leg of the L-shape, in meters. */
        const val PATH_LEG_2 = 0.5

        /** Radius of the arc, in meters. */
        const val ARC_RADIUS = 0.6

        /** Angle of the arc (a quarter turn), in radians. */
        const val ARC_ANGLE = PI / 2.0

        /** Time the path moves take, in seconds. */
        const val PATH_MOVE = 3.0

        /** Rest before the path moves, in seconds. */
        const val PATH_REST = 1.0

        /** Duration of the path trajectories, in seconds. */
        const val PATH_DURATION = 6.0

        /** Zero vector. */
        val ZERO = doubleArrayOf(0.0, 0.0, 0.0)

        /** Peak ENU displacement `[east, north, up]` of the combined trajectory, in meters. */
        val AMPLITUDES = doubleArrayOf(0.3, -0.2, 0.1)

        /** Period of each ENU axis of the combined trajectory, in seconds. */
        val PERIODS = doubleArrayOf(4.0, 6.0, 3.0)

        /** Body rotation axis (not normalized) of the combined trajectory. */
        val ROTATION_AXIS = doubleArrayOf(1.0, 2.0, -3.0)

        /** Body angular rate of the combined trajectory, in rad/s. */
        const val ROTATION_RATE = 0.9

        /** Duration of the combined trajectory: a common multiple of [PERIODS], in seconds. */
        const val TRANSLATION_ROTATION_DURATION = 12.0

        /** Length of the move-and-stop trajectory, in meters. */
        const val MOVE_DISTANCE = 0.6

        /** Time the move of the move-and-stop trajectory takes, in seconds. */
        const val MOVE_SECONDS = 1.5

        /** Rest before the move of the move-and-stop trajectory, in seconds. */
        const val MOVE_REST = 1.0

        /** Duration of the move-and-stop trajectory, in seconds. */
        const val MOVE_DURATION = 5.0

        /** Direction `[east, north, up]` (norm 3) of the move-and-stop trajectory. */
        val MOVE_DIRECTION = doubleArrayOf(1.0, 2.0, -2.0)
    }
}
