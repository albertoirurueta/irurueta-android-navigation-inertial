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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

/**
 * Tests of [ExperimentMetrics] with synthetic samples of known drift, rotation and displacement.
 */
class ExperimentMetricsTest {

    @Test
    fun emptyMetrics_haveNoValues() {
        val metrics = ExperimentMetrics()

        assertEquals(0, metrics.sampleCount)
        assertNull(metrics.attitudeDriftDegrees)
        assertNull(metrics.positionErrorMeters)
        assertNull(metrics.durationSeconds)
        assertNull(metrics.rotationErrorDegrees(90.0))
        assertNull(metrics.snapshot().attitudeDriftDegrees)
    }

    @Test
    fun constructor_withInvalidDisplacement_throws() {
        for (value in doubleArrayOf(-0.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            try {
                ExperimentMetrics(value)
                fail("expected IllegalArgumentException")
            } catch (expected: IllegalArgumentException) {
                // expected
            }
        }
    }

    @Test
    fun attitudeDrift_isLargestAngleFromFirstAttitude() {
        val metrics = ExperimentMetrics()
        addYaw(metrics, 0L, 10.0)
        addYaw(metrics, 1_000_000_000L, 10.5)
        addYaw(metrics, 2_000_000_000L, 12.0)
        addYaw(metrics, 3_000_000_000L, 11.0)

        assertEquals(2.0, metrics.attitudeDriftDegrees!!, 1e-9)
        assertEquals(3.0, metrics.durationSeconds!!, 1e-12)
        assertEquals(4, metrics.sampleCount)
    }

    @Test
    fun attitudeDrift_ofUnnormalizedAndNegatedQuaternion_isSameAngle() {
        val metrics = ExperimentMetrics()
        metrics.addSample(0L, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        // q and -q are the same rotation, scaled by 3
        val half = Math.toRadians(30.0) / 2.0
        metrics.addSample(1L, -3.0 * cos(half), 0.0, 0.0, -3.0 * sin(half), 0.0, 0.0, 0.0)

        assertEquals(30.0, metrics.attitudeDriftDegrees!!, 1e-9)
    }

    @Test
    fun attitudeDrift_ofTinyAngle_isAccurate() {
        val metrics = ExperimentMetrics()
        addYaw(metrics, 0L, 0.0)
        addYaw(metrics, 1L, 1e-6)

        assertEquals(1e-6, metrics.attitudeDriftDegrees!!, 1e-12)
    }

    @Test
    fun rotationError_ofQuarterTurn_isDifferenceToNinetyDegrees() {
        for (yaw in doubleArrayOf(88.0, 92.0, -88.0, -92.0)) {
            val metrics = ExperimentMetrics()
            addYaw(metrics, 0L, 30.0)
            addYaw(metrics, 1L, 30.0 + yaw)

            assertEquals("yaw $yaw", 2.0, metrics.rotationErrorDegrees(90.0)!!, 1e-9)
        }
    }

    @Test
    fun rotationError_ofHalfTurn_isTheSameOnBothSidesOfHalfATurn() {
        // 182 degrees reads as 178 degrees the other way round, which is still 2 degrees of error
        for (yaw in doubleArrayOf(178.0, 182.0, -178.0, -182.0)) {
            val metrics = ExperimentMetrics()
            addYaw(metrics, 0L, 10.0)
            addYaw(metrics, 1L, 10.0 + yaw)

            assertEquals("yaw $yaw", 2.0, metrics.rotationErrorDegrees(180.0)!!, 1e-9)
        }
        val exact = ExperimentMetrics()
        addYaw(exact, 0L, 0.0)
        addYaw(exact, 1L, 180.0)

        assertEquals(0.0, exact.rotationErrorDegrees(180.0)!!, 1e-9)
    }

    @Test
    fun rotationError_usesTheLastAttitudeOnly() {
        val metrics = ExperimentMetrics()
        addYaw(metrics, 0L, 0.0)
        addYaw(metrics, 1L, 120.0)
        addYaw(metrics, 2L, 89.0)

        assertEquals(1.0, metrics.rotationErrorDegrees(90.0)!!, 1e-9)
    }

    @Test
    fun rotationError_withExpectedAngleOutOfRange_throws() {
        val metrics = ExperimentMetrics()
        addYaw(metrics, 0L, 0.0)

        for (expectedDegrees in doubleArrayOf(-1.0, 180.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            try {
                metrics.rotationErrorDegrees(expectedDegrees)
                fail("expected IllegalArgumentException")
            } catch (expected: IllegalArgumentException) {
                // expected
            }
        }
    }

    @Test
    fun positionError_atRest_isDisplacementNorm() {
        val metrics = ExperimentMetrics()
        metrics.addSample(0L, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0)
        metrics.addSample(1L, 1.0, 0.0, 0.0, 0.0, 1.0 + 0.003, 1.0 + 0.004, 1.0)

        assertEquals(0.005, metrics.positionErrorMeters!!, 1e-12)
    }

    @Test
    fun positionError_afterMove_isDifferenceToExpectedLength() {
        val metrics = ExperimentMetrics(expectedDisplacementMeters = 0.5)
        metrics.addSample(0L, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        metrics.addSample(1L, 1.0, 0.0, 0.0, 0.0, 0.0, 0.54, 0.0)

        assertEquals(0.04, metrics.positionErrorMeters!!, 1e-12)
        assertEquals(0.5, metrics.expectedDisplacementMeters, 0.0)
    }

    @Test
    fun addSample_withNonFiniteValue_throwsAndKeepsPreviousSamples() {
        val metrics = ExperimentMetrics()
        metrics.addSample(0L, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        try {
            metrics.addSample(1L, 1.0, 0.0, 0.0, 0.0, Double.NaN, 0.0, 0.0)
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            // expected
        }
        try {
            metrics.addSample(1L, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            // expected
        }

        assertEquals(1, metrics.sampleCount)
    }

    @Test
    fun snapshot_copiesValues_andResetDiscardsSamples() {
        val metrics = ExperimentMetrics()
        addYaw(metrics, 0L, 0.0)
        addYaw(metrics, 2_000_000_000L, 4.0)

        val snapshot = metrics.snapshot()
        metrics.reset()

        assertEquals(2, snapshot.sampleCount)
        assertEquals(4.0, snapshot.attitudeDriftDegrees!!, 1e-9)
        assertEquals(0.0, snapshot.positionErrorMeters!!, 0.0)
        assertEquals(2.0, snapshot.durationSeconds!!, 1e-12)
        assertEquals(0, metrics.sampleCount)
        assertNull(metrics.attitudeDriftDegrees)
        // a new run is independent of the previous one
        addYaw(metrics, 5L, 7.0)
        assertEquals(0.0, metrics.attitudeDriftDegrees!!, 1e-12)
        assertTrue(metrics.sampleCount == 1)
    }

    private fun addYaw(metrics: ExperimentMetrics, timestampNanos: Long, yawDegrees: Double) {
        val half = Math.toRadians(yawDegrees) / 2.0
        metrics.addSample(timestampNanos, cos(half), 0.0, 0.0, sin(half), 0.0, 0.0, 0.0)
    }
}
