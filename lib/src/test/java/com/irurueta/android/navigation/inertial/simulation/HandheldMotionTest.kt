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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.sqrt

class HandheldMotionTest {

    @Test
    fun slowSwing_isConsistent() {
        assertConsistent(HandheldMotion.slowSwing())
    }

    @Test
    fun slowSwing_hasDefaultDuration_andMotionWithinAmplitude() {
        val traj = HandheldMotion.slowSwing(amplitudeMeters = 0.2)
        assertEquals(HandheldMotion.DEFAULT_DURATION_SECONDS, traj.durationSeconds, 0.0)
        var maxPosition = 0.0
        var t = 0.0
        while (t <= traj.durationSeconds) {
            maxPosition = maxOf(maxPosition, norm(traj.truthAt(t).positionEnu))
            t += 0.01
        }
        assertEquals(0.2, maxPosition, 1e-3)
    }

    @Test
    fun slowSwing_frequencyIsFarBelowAGait() {
        val traj = HandheldMotion.slowSwing(periodSeconds = 2.5)
        // vertical acceleration stays zero and horizontal peak is A w^2
        val w = 2.0 * Math.PI / 2.5
        var maxAcceleration = 0.0
        var t = 0.0
        while (t <= traj.durationSeconds) {
            val a = traj.accelerationEnu(t)
            assertEquals(0.0, a[2], 0.0)
            maxAcceleration = maxOf(maxAcceleration, norm(a))
            t += 0.01
        }
        assertEquals(0.15 * w * w, maxAcceleration, 1e-3)
    }

    @Test
    fun slowSwing_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.slowSwing(amplitudeMeters = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.slowSwing(periodSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.slowSwing(directionEnu = doubleArrayOf(0.0, 0.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.slowSwing(axis = doubleArrayOf(1.0, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.slowSwing(duration = 0.0)
        }
    }

    @Test
    fun rotateInPlace_isConsistent() {
        assertConsistent(HandheldMotion.rotateInPlace())
    }

    @Test
    fun rotateInPlace_staysAtTheOrigin_andRotates() {
        val traj = HandheldMotion.rotateInPlace()
        var maxRate = 0.0
        var t = 0.0
        while (t <= traj.durationSeconds) {
            assertEquals(0.0, norm(traj.truthAt(t).positionEnu), 0.0)
            assertEquals(0.0, norm(traj.truthAt(t).velocityEnu), 0.0)
            assertEquals(0.0, norm(traj.accelerationEnu(t)), 0.0)
            maxRate = maxOf(maxRate, norm(traj.angularRateDevice(t)))
            t += 0.01
        }
        assertTrue(maxRate > 0.3)
    }

    @Test
    fun rotateInPlace_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.rotateInPlace(yawPeriodSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.rotateInPlace(pitchPeriodSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.rotateInPlace(yawAmplitudeRad = Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.rotateInPlace(duration = -1.0)
        }
    }

    @Test
    fun tremorWithTranslation_isConsistent() {
        assertConsistent(HandheldMotion.tremorWithTranslation(SEED), VELOCITY_TOLERANCE_TREMOR)
    }

    @Test
    fun tremorWithTranslation_displacementIsSmall_andDeterministic() {
        val a = HandheldMotion.tremorWithTranslation(SEED)
        val b = HandheldMotion.tremorWithTranslation(SEED)
        var t = 0.0
        while (t <= a.durationSeconds) {
            val p = a.truthAt(t).positionEnu
            // at most the amplitude on each axis
            for (x in p) {
                assertTrue(abs(x) <= HandheldMotion.DEFAULT_TREMOR_POSITION_METERS + 1e-12)
            }
            assertEquals(p[0], b.truthAt(t).positionEnu[0], 0.0)
            t += 0.01
        }
    }

    @Test
    fun tremorWithTranslation_differentSeeds_differ() {
        val a = HandheldMotion.tremorWithTranslation(1L).truthAt(3.0).positionEnu
        val b = HandheldMotion.tremorWithTranslation(2L).truthAt(3.0).positionEnu
        assertTrue(abs(a[0] - b[0]) + abs(a[1] - b[1]) + abs(a[2] - b[2]) > 0.0)
    }

    @Test
    fun tremorWithTranslation_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.tremorWithTranslation(SEED, positionAmplitudeMeters = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HandheldMotion.tremorWithTranslation(SEED, frequencyHz = 0.0)
        }
    }

    /**
     * Checks unit attitude, velocity as derivative of position, acceleration as derivative of
     * velocity and the body rate as the finite difference of the attitude.
     */
    private fun assertConsistent(traj: Trajectory, accelerationTolerance: Double = 1e-5) {
        var t = 0.01
        while (t < traj.durationSeconds - 0.01) {
            val q = traj.truthAt(t).attitude
            assertEquals(1.0, sqrt(q.a * q.a + q.b * q.b + q.c * q.c + q.d * q.d), 1e-12)

            val before = traj.truthAt(t - FD_STEP)
            val after = traj.truthAt(t + FD_STEP)
            val velocity = traj.truthAt(t).velocityEnu
            val acceleration = traj.accelerationEnu(t)
            for (i in 0..2) {
                assertEquals(
                    "t=$t i=$i", (after.positionEnu[i] - before.positionEnu[i]) / (2.0 * FD_STEP),
                    velocity[i], 1e-6
                )
                assertEquals(
                    "t=$t i=$i", (after.velocityEnu[i] - before.velocityEnu[i]) / (2.0 * FD_STEP),
                    acceleration[i], accelerationTolerance
                )
            }
            val rate = traj.angularRateDevice(t)
            val d = mul(conj(arr(before.attitude)), arr(after.attitude))
            val sign = if (d[0] < 0.0) -1.0 else 1.0
            for (i in 0..2) {
                assertEquals("t=$t i=$i", 2.0 * sign * d[i + 1] / (2.0 * FD_STEP), rate[i], 1e-6)
            }
            t += 0.07
        }
    }

    private fun arr(q: com.irurueta.geometry.Quaternion) = doubleArrayOf(q.a, q.b, q.c, q.d)

    private fun mul(p: DoubleArray, q: DoubleArray) = doubleArrayOf(
        p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
        p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
        p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
        p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]
    )

    private fun conj(q: DoubleArray) = doubleArrayOf(q[0], -q[1], -q[2], -q[3])

    private fun norm(v: DoubleArray) = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

    private companion object {
        /** Half step of the central finite differences, in seconds. */
        const val FD_STEP = 1e-4

        /** Seed of the tremor tests. */
        const val SEED = 7L

        /**
         * Acceleration tolerance of the tremor: the finite difference error is
         * `h² / 6 · A (2π f)⁵`, below 1e-4 m/s² for 0.5 mm at 6 Hz.
         */
        const val VELOCITY_TOLERANCE_TREMOR = 1e-4
    }
}
