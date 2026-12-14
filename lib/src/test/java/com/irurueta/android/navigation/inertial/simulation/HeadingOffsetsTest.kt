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

import com.irurueta.android.navigation.inertial.simulation.scenarios.WalkingWifiScenario
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Locale
import kotlin.math.PI
import kotlin.math.sqrt

/**
 * Tests of [HeadingOffsets]: the rotation of an attitude about the down axis, the drifting yaw and
 * the yaw information bound of a set of position fixes.
 */
class HeadingOffsetsTest {

    @Test
    fun rotateAboutDown_tiltedAttitude_addsYawAndKeepsTilt() {
        for (yawDeg in doubleArrayOf(0.0, 10.0, 90.0, -135.0, 179.0)) {
            val yaw = Math.toRadians(yawDeg)
            val attitude = Quaternion(ROLL, PITCH, HEADING)
            val result = Quaternion()

            HeadingOffsets.rotateAboutDown(attitude, yaw, result)

            val angles = result.toEulerAngles()
            assertEquals(ROLL, angles[0], ANGLE_TOLERANCE)
            assertEquals(PITCH, angles[1], ANGLE_TOLERANCE)
            assertEquals(0.0, Metrics.angleDifferenceRad(angles[2], HEADING + yaw), ANGLE_TOLERANCE)
            // the input is not modified
            val input = attitude.toEulerAngles()
            assertEquals(HEADING, input[2], ANGLE_TOLERANCE)
        }
    }

    @Test
    fun rotateAboutDown_tiltedAttitude_keepsGravityInBodyFrame() {
        val attitude = Quaternion(ROLL, PITCH, HEADING)
        val result = Quaternion()

        HeadingOffsets.rotateAboutDown(attitude, 1.0, result)

        // third row of the body-to-NED rotation: the down axis expressed in the body frame
        val expected = attitude.asInhomogeneousMatrix()
        val actual = result.asInhomogeneousMatrix()
        for (column in 0 until 3) {
            assertEquals(
                expected.getElementAt(2, column),
                actual.getElementAt(2, column),
                ANGLE_TOLERANCE
            )
        }
    }

    @Test
    fun rotateAboutDown_isTheLeftProductOfQuaternion() {
        val attitude = Quaternion(ROLL, PITCH, HEADING)
        val yaw = -0.7
        val expected = Quaternion()
        Quaternion.product(Quaternion(doubleArrayOf(0.0, 0.0, 1.0), yaw), attitude, expected)
        val result = Quaternion()

        HeadingOffsets.rotateAboutDown(attitude, yaw, result)

        assertEquals(expected.a, result.a, ANGLE_TOLERANCE)
        assertEquals(expected.b, result.b, ANGLE_TOLERANCE)
        assertEquals(expected.c, result.c, ANGLE_TOLERANCE)
        assertEquals(expected.d, result.d, ANGLE_TOLERANCE)
    }

    @Test
    fun rotateAboutDown_sameInstanceAsResult_rotatesInPlace() {
        val attitude = Quaternion(ROLL, PITCH, HEADING)
        val expected = Quaternion()
        HeadingOffsets.rotateAboutDown(attitude, 0.4, expected)

        HeadingOffsets.rotateAboutDown(attitude, 0.4, attitude)

        assertEquals(expected.a, attitude.a, 0.0)
        assertEquals(expected.b, attitude.b, 0.0)
        assertEquals(expected.c, attitude.c, 0.0)
        assertEquals(expected.d, attitude.d, 0.0)
    }

    @Test
    fun rotateAboutDown_wholeTurn_isTheSameRotation() {
        val attitude = Quaternion(ROLL, PITCH, HEADING)
        val result = Quaternion()

        HeadingOffsets.rotateAboutDown(attitude, 2.0 * PI, result)

        assertEquals(0.0, Metrics.attitudeErrorRad(result, attitude), ANGLE_TOLERANCE)
    }

    @Test
    fun driftingYaw_returnsStartPlusDrift() {
        assertEquals(0.3, HeadingOffsets.driftingYaw(0.3, 0.01, 0.0), 0.0)
        assertEquals(0.3, HeadingOffsets.driftingYaw(0.3, 0.0, 25.0), 0.0)
        assertEquals(0.55, HeadingOffsets.driftingYaw(0.3, 0.01, 25.0), 1e-15)
        assertEquals(-0.2, HeadingOffsets.driftingYaw(0.3, -0.02, 25.0), 1e-15)
        // not wrapped
        assertEquals(3.0 + 0.1 * 60.0, HeadingOffsets.driftingYaw(3.0, 0.1, 60.0), 1e-12)
    }

    @Test
    fun yawInformationBound_twoPoints_returnsSigmaOverSpread() {
        // two points 2 m apart: 1 m from their centroid each, so the spread is 2 m²
        val times = doubleArrayOf(0.0, 3.0)
        val positions = listOf(doubleArrayOf(5.0, 1.0), doubleArrayOf(5.0, 3.0))

        assertEquals(
            3.0 / sqrt(2.0),
            HeadingOffsets.yawInformationBound(times, positions, 3.0),
            1e-12
        )
    }

    @Test
    fun yawInformationBound_usesOnlyHorizontalComponentsAndFixesUpToTime() {
        val times = doubleArrayOf(0.0, 3.0, 6.0)
        val positions = listOf(
            doubleArrayOf(0.0, 0.0, 7.0),
            doubleArrayOf(4.0, 0.0, -2.0),
            doubleArrayOf(4.0, 30.0, 1.0)
        )

        // the fix at 6 s is left out: spread 2² + 2² = 8 m²; the limit is inclusive
        assertEquals(
            1.0 / sqrt(8.0),
            HeadingOffsets.yawInformationBound(times, positions, 1.0, 5.0),
            1e-12
        )
        assertEquals(
            1.0 / sqrt(8.0),
            HeadingOffsets.yawInformationBound(times, positions, 1.0, 3.0),
            1e-12
        )
        // with the three of them the bound is tighter
        assertTrue(
            HeadingOffsets.yawInformationBound(times, positions, 1.0) < 1.0 / sqrt(8.0)
        )
    }

    @Test
    fun yawInformationBound_noInformation_returnsInfinity() {
        val times = doubleArrayOf(0.0, 3.0)
        val same = listOf(doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 2.0))
        val apart = listOf(doubleArrayOf(1.0, 2.0), doubleArrayOf(4.0, 2.0))
        val infinity = Double.POSITIVE_INFINITY

        // all at the same place
        assertEquals(infinity, HeadingOffsets.yawInformationBound(times, same, 4.0), 0.0)
        // a single fix
        assertEquals(infinity, HeadingOffsets.yawInformationBound(times, apart, 4.0, 1.0), 0.0)
        // no fix
        assertEquals(infinity, HeadingOffsets.yawInformationBound(times, apart, 4.0, -1.0), 0.0)
        assertEquals(
            infinity,
            HeadingOffsets.yawInformationBound(DoubleArray(0), emptyList(), 4.0),
            0.0
        )
    }

    @Test
    fun yawInformationBound_invalidArguments_throwsIllegalArgumentException() {
        val times = doubleArrayOf(0.0, 3.0)
        val positions = listOf(doubleArrayOf(1.0, 2.0), doubleArrayOf(4.0, 2.0))

        assertThrows(IllegalArgumentException::class.java) {
            HeadingOffsets.yawInformationBound(doubleArrayOf(0.0), positions, 4.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            HeadingOffsets.yawInformationBound(
                times, listOf(doubleArrayOf(1.0, 2.0), doubleArrayOf(4.0)), 4.0
            )
        }
        for (sigma in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingOffsets.yawInformationBound(times, positions, sigma)
            }
        }
    }

    @Test
    fun yawInformationBound_standardWalkingScenario_matchesHandValue() {
        val data = WalkingWifiScenario.standard(RATE_HZ)
        val fixes = data.syntheticFixes
        val times = DoubleArray(fixes.size) {
            (fixes[it].timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND
        }
        val positions = fixes.map { it.truePositionMap }
        val sigma = WalkingWifiScenario.syntheticFixSettings().horizontalStdMeters

        val at30 = HeadingOffsets.yawInformationBound(times, positions, sigma, 30.0)
        val at60 = HeadingOffsets.yawInformationBound(times, positions, sigma, 60.0)

        println(
            "Yaw information bound of WalkingWifiScenario.standard (sigma = $sigma m): " +
                "30 s: %.4f rad (%.2f deg, %d fixes), 60 s: %.4f rad (%.2f deg, %d fixes)".format(
                    Locale.ROOT,
                    at30,
                    Math.toDegrees(at30),
                    times.count { it <= 30.0 },
                    at60,
                    Math.toDegrees(at60),
                    times.count { it <= 60.0 }
                )
        )

        // hand value: the 11 fixes at 0, 3, …, 30 s have a spread of about 550 m², 4 / sqrt(550)
        assertEquals(HAND_BOUND_AT_30_S, at30, HAND_TOLERANCE * HAND_BOUND_AT_30_S)
        // more fixes over a longer walk can only add information
        assertTrue(at60 < at30)
        assertEquals(at60, HeadingOffsets.yawInformationBound(times, positions, sigma), 0.0)
    }

    private companion object {
        /** Roll of the attitude under test, in radians. */
        const val ROLL = 0.2

        /** Pitch of the attitude under test, in radians. */
        const val PITCH = -0.4

        /** Heading (yaw about down) of the attitude under test, in radians. */
        const val HEADING = 0.5

        /** Tolerance of the comparisons of angles and quaternion components. */
        const val ANGLE_TOLERANCE = 1e-12

        /** Sampling rate of the scenario; the fixes do not depend on it. */
        const val RATE_HZ = 50

        /** Nanoseconds in a second. */
        const val NANOS_PER_SECOND = 1e9

        /** Bound at 30 s computed by hand in the plan of #58, in radians. */
        const val HAND_BOUND_AT_30_S = 0.17

        /** Relative tolerance of the comparison with the hand value. */
        const val HAND_TOLERANCE = 0.2
    }
}
