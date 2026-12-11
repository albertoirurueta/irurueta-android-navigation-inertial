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

package com.irurueta.android.navigation.inertial

import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.random.Random

/**
 * Tests of [AttitudeDiagnostics] with synthetic quaternions whose relative rotation is known.
 */
class AttitudeDiagnosticsTest {

    @Test
    fun angleBetweenRadians_equalAttitudes_isZero() {
        val random = Random(SEED)
        repeat(TIMES) {
            val q = randomAttitude(random)
            val same = Quaternion(q.a, q.b, q.c, q.d)

            assertEquals(0.0, AttitudeDiagnostics.angleBetweenRadians(q, same), ZERO_TOLERANCE)
            assertEquals(0.0, AttitudeDiagnostics.angleBetweenRadians(q, q), ZERO_TOLERANCE)
        }
    }

    @Test
    fun angleBetweenRadians_oppositeSignQuaternions_isZero() {
        val random = Random(SEED)
        repeat(TIMES) {
            val q = randomAttitude(random)
            val negated = Quaternion(-q.a, -q.b, -q.c, -q.d)

            assertEquals(0.0, AttitudeDiagnostics.angleBetweenRadians(q, negated), ZERO_TOLERANCE)
        }
    }

    @Test
    fun angleBetweenRadians_knownRotationAboutRandomAxis_isThatAngle() {
        val random = Random(SEED)
        val expected = Math.toRadians(ANGLE_DEGREES)
        repeat(TIMES) {
            val q = randomAttitude(random)
            val delta = rotation(randomAxis(random), expected)

            // body-frame increment (right product) and navigation-frame increment (left product)
            val right = product(q, delta)
            val left = product(delta, q)

            assertEquals(expected, AttitudeDiagnostics.angleBetweenRadians(q, right), TOLERANCE)
            assertEquals(expected, AttitudeDiagnostics.angleBetweenRadians(q, left), TOLERANCE)
            assertEquals(
                ANGLE_DEGREES,
                Math.toDegrees(AttitudeDiagnostics.angleBetweenRadians(q, right)),
                DEGREES_TOLERANCE
            )
        }
    }

    @Test
    fun angleBetweenRadians_rotationsUpToHalfTurn_areShortestAngle() {
        val axis = doubleArrayOf(0.0, 0.0, 1.0)
        val identity = Quaternion(1.0, 0.0, 0.0, 0.0)

        assertEquals(
            Math.PI / 2.0,
            AttitudeDiagnostics.angleBetweenRadians(identity, rotation(axis, Math.PI / 2.0)),
            TOLERANCE
        )
        assertEquals(
            Math.PI,
            AttitudeDiagnostics.angleBetweenRadians(identity, rotation(axis, Math.PI)),
            TOLERANCE
        )
        // 270 degrees one way is 90 degrees the other way
        assertEquals(
            Math.PI / 2.0,
            AttitudeDiagnostics.angleBetweenRadians(identity, rotation(axis, 1.5 * Math.PI)),
            TOLERANCE
        )
    }

    @Test
    fun angleBetweenRadians_swappedArguments_isSymmetric() {
        val random = Random(SEED)
        repeat(TIMES) {
            val a = randomAttitude(random)
            val b = randomAttitude(random)

            assertEquals(
                AttitudeDiagnostics.angleBetweenRadians(a, b),
                AttitudeDiagnostics.angleBetweenRadians(b, a),
                0.0
            )
        }
    }

    @Test
    fun angleBetweenRadians_nonNormalisedInputs_givesSameAngleAndKeepsInputs() {
        val random = Random(SEED)
        val expected = Math.toRadians(ANGLE_DEGREES)
        repeat(TIMES) {
            val q = randomAttitude(random)
            val rotated = product(q, rotation(randomAxis(random), expected))
            val scaleA = 0.1 + 10.0 * random.nextDouble()
            val scaleB = -(0.1 + 10.0 * random.nextDouble())
            val a = Quaternion(scaleA * q.a, scaleA * q.b, scaleA * q.c, scaleA * q.d)
            val b = Quaternion(
                scaleB * rotated.a,
                scaleB * rotated.b,
                scaleB * rotated.c,
                scaleB * rotated.d
            )
            val aBefore = doubleArrayOf(a.a, a.b, a.c, a.d)
            val bBefore = doubleArrayOf(b.a, b.b, b.c, b.d)

            val angle = AttitudeDiagnostics.angleBetweenRadians(a, b)

            assertEquals(expected, angle, TOLERANCE)
            assertTrue(aBefore.contentEquals(doubleArrayOf(a.a, a.b, a.c, a.d)))
            assertTrue(bBefore.contentEquals(doubleArrayOf(b.a, b.b, b.c, b.d)))
        }
    }

    @Test
    fun angleBetweenRadians_zeroNormOrNonFiniteInput_isNaN() {
        val identity = Quaternion(1.0, 0.0, 0.0, 0.0)
        val zero = Quaternion(0.0, 0.0, 0.0, 0.0)
        val nan = Quaternion(Double.NaN, 0.0, 0.0, 0.0)

        assertTrue(AttitudeDiagnostics.angleBetweenRadians(identity, zero).isNaN())
        assertTrue(AttitudeDiagnostics.angleBetweenRadians(zero, identity).isNaN())
        assertTrue(AttitudeDiagnostics.angleBetweenRadians(identity, nan).isNaN())
    }

    @Test
    fun tiltAngleBetweenRadians_headingRotation_isZero() {
        val random = Random(SEED)
        val up = doubleArrayOf(0.0, 0.0, 1.0)
        repeat(TIMES) {
            val a = randomAttitude(random)
            val heading = Math.toRadians(random.nextDouble(-180.0, 180.0))
            // a rotation about the vertical axis of the navigation frame (on the left)
            val b = product(rotation(up, heading), a)

            assertEquals(0.0, AttitudeDiagnostics.tiltAngleBetweenRadians(a, b), ZERO_TOLERANCE)
        }
    }

    @Test
    fun tiltAngleBetweenRadians_knownTiltWithArbitraryHeadings_isThatTilt() {
        val random = Random(SEED)
        val up = doubleArrayOf(0.0, 0.0, 1.0)
        val tilt = Math.toRadians(ANGLE_DEGREES)
        repeat(TIMES) {
            // b is a tilted by ANGLE_DEGREES about a horizontal axis, then both get unrelated
            // headings
            val axisAngle = random.nextDouble(0.0, 2.0 * Math.PI)
            val horizontal = doubleArrayOf(cos(axisAngle), sin(axisAngle), 0.0)
            val a = rotation(up, random.nextDouble(-Math.PI, Math.PI))
            val b = product(
                rotation(up, random.nextDouble(-Math.PI, Math.PI)),
                rotation(horizontal, tilt)
            )

            assertEquals(tilt, AttitudeDiagnostics.tiltAngleBetweenRadians(a, b), TOLERANCE)
            assertEquals(tilt, AttitudeDiagnostics.tiltAngleBetweenRadians(b, a), TOLERANCE)
        }
    }

    @Test
    fun tiltAngleBetweenRadians_nonNormalisedInputs_givesSameAngle() {
        val random = Random(SEED)
        val a = randomAttitude(random)
        val b = randomAttitude(random)
        val expected = AttitudeDiagnostics.tiltAngleBetweenRadians(a, b)
        val scaledA = Quaternion(3.0 * a.a, 3.0 * a.b, 3.0 * a.c, 3.0 * a.d)
        val scaledB = Quaternion(-0.5 * b.a, -0.5 * b.b, -0.5 * b.c, -0.5 * b.d)

        assertEquals(
            expected, AttitudeDiagnostics.tiltAngleBetweenRadians(scaledA, scaledB), TOLERANCE
        )
    }

    @Test
    fun tiltAngleBetweenRadians_zeroNormOrNonFiniteInput_isNaN() {
        val identity = Quaternion(1.0, 0.0, 0.0, 0.0)

        assertTrue(
            AttitudeDiagnostics.tiltAngleBetweenRadians(
                Quaternion(0.0, 0.0, 0.0, 0.0), identity
            ).isNaN()
        )
        assertTrue(
            AttitudeDiagnostics.tiltAngleBetweenRadians(
                identity, Quaternion(Double.NaN, 0.0, 0.0, 0.0)
            ).isNaN()
        )
    }

    private fun randomAxis(random: Random): DoubleArray {
        while (true) {
            val x = random.nextDouble(-1.0, 1.0)
            val y = random.nextDouble(-1.0, 1.0)
            val z = random.nextDouble(-1.0, 1.0)
            val norm = sqrt(x * x + y * y + z * z)
            if (norm > MIN_AXIS_NORM && norm <= 1.0) {
                return doubleArrayOf(x / norm, y / norm, z / norm)
            }
        }
    }

    private fun randomAttitude(random: Random): Quaternion =
        rotation(randomAxis(random), random.nextDouble(-Math.PI, Math.PI))

    /** Unit quaternion `(cos(θ/2), sin(θ/2)·axis)` of a rotation of [angle] radians. */
    private fun rotation(axis: DoubleArray, angle: Double): Quaternion {
        val s = sin(angle / 2.0)
        return Quaternion(cos(angle / 2.0), s * axis[0], s * axis[1], s * axis[2])
    }

    /** Hamilton product `p ⊗ q`, written out so the test does not rely on the library. */
    private fun product(p: Quaternion, q: Quaternion): Quaternion = Quaternion(
        p.a * q.a - p.b * q.b - p.c * q.c - p.d * q.d,
        p.a * q.b + p.b * q.a + p.c * q.d - p.d * q.c,
        p.a * q.c - p.b * q.d + p.c * q.a + p.d * q.b,
        p.a * q.d + p.b * q.c - p.c * q.b + p.d * q.a
    )

    private companion object {
        const val SEED = 20
        const val TIMES = 100
        const val ANGLE_DEGREES = 30.0
        const val TOLERANCE = 1e-9

        /** `acos` near one resolves only about `sqrt(machine epsilon)` radians. */
        const val ZERO_TOLERANCE = 1e-7
        const val DEGREES_TOLERANCE = 1e-7
        const val MIN_AXIS_NORM = 1e-3
    }
}
