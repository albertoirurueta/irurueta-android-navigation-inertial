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
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test
import kotlin.math.PI
import kotlin.math.sqrt

class TrajectoriesTest {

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
}
