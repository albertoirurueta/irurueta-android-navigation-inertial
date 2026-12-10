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

package com.irurueta.android.navigation.inertial.processors.distance

import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class DistanceEstimateTest {

    @Test
    fun constructor_hasExpectedDefaults() {
        val estimate = DistanceEstimate()

        assertTrue(estimate.isValid)
        assertFalse(estimate.isEndMarked)
        assertFalse(estimate.hasCovariance)
        assertFalse(estimate.isResolved)
        assertEquals(0.0, estimate.duration, 0.0)
        assertEquals(PositionFrame.LOCAL_NED, estimate.displacementCovariance.frame)
        assertTrue(estimate.distance3dStandardDeviation.isNaN())
    }

    @Test
    fun duration_isInSeconds() {
        val estimate = DistanceEstimate()
        estimate.startTimestamp = 1_000_000_000L
        estimate.endTimestamp = 3_500_000_000L

        assertEquals(2.5, estimate.duration, 1e-12)
    }

    @Test
    fun standardDeviation_nanWithoutCovariance_valueWithCovariance() {
        val estimate = filled()
        estimate.hasCovariance = false

        assertTrue(estimate.distance3dStandardDeviation.isNaN())
        assertTrue(estimate.distanceHorizontalStandardDeviation.isNaN())
        assertTrue(estimate.pathLength3dStandardDeviation.isNaN())
        assertTrue(estimate.pathLengthHorizontalStandardDeviation.isNaN())
        for (kind in DistanceKind.values()) {
            assertTrue(estimate.getConfidenceMargin(kind, 0.95).isNaN())
        }

        estimate.hasCovariance = true

        assertEquals(0.1, estimate.distance3dStandardDeviation, 1e-12)
        assertEquals(0.2, estimate.distanceHorizontalStandardDeviation, 1e-12)
        assertEquals(0.3, estimate.pathLength3dStandardDeviation, 1e-12)
        assertEquals(0.4, estimate.pathLengthHorizontalStandardDeviation, 1e-12)
    }

    @Test
    fun getters_byKind() {
        val estimate = filled()

        assertEquals(5.0, estimate.getValue(DistanceKind.DISTANCE_3D), 0.0)
        assertEquals(4.0, estimate.getValue(DistanceKind.DISTANCE_HORIZONTAL), 0.0)
        assertEquals(7.0, estimate.getValue(DistanceKind.PATH_LENGTH_3D), 0.0)
        assertEquals(6.0, estimate.getValue(DistanceKind.PATH_LENGTH_HORIZONTAL), 0.0)
        assertEquals(0.01, estimate.getVariance(DistanceKind.DISTANCE_3D), 0.0)
        assertEquals(0.04, estimate.getVariance(DistanceKind.DISTANCE_HORIZONTAL), 0.0)
        assertEquals(0.09, estimate.getVariance(DistanceKind.PATH_LENGTH_3D), 0.0)
        assertEquals(0.16, estimate.getVariance(DistanceKind.PATH_LENGTH_HORIZONTAL), 0.0)
        assertEquals(0.3, estimate.getStandardDeviation(DistanceKind.PATH_LENGTH_3D), 1e-12)
    }

    @Test
    fun getConfidenceMargin_convertsConfidenceIntoFactor() {
        val estimate = filled()

        // 1, 2 and 3 sigma of a normal distribution
        assertEquals(0.1, estimate.getConfidenceMargin(DistanceKind.DISTANCE_3D, 0.6826894921370859), 1e-7)
        assertEquals(0.4, estimate.getConfidenceMargin(DistanceKind.DISTANCE_HORIZONTAL, 0.9544997361036416), 1e-7)
        assertEquals(0.9, estimate.getConfidenceMargin(DistanceKind.PATH_LENGTH_3D, 0.9973002039367398), 1e-7)
        assertEquals(1.959964 * 0.4, estimate.getConfidenceMargin(DistanceKind.PATH_LENGTH_HORIZONTAL), 1e-6)
    }

    @Test
    fun getConfidenceMargin_factorConvertsBackIntoConfidence() {
        val estimate = filled()

        for (confidence in doubleArrayOf(0.1, 0.5, 0.9, 0.99)) {
            val k = estimate.getConfidenceMargin(DistanceKind.DISTANCE_3D, confidence) / 0.1
            assertEquals(confidence, ConfidenceFactor.perAxisConfidence(k), 1e-8)
        }
    }

    @Test
    fun getConfidenceMargin_invalidConfidence_throws() {
        val estimate = filled()

        for (confidence in doubleArrayOf(-0.1, 0.0, 1.0, Double.NaN)) {
            assertThrows(IllegalArgumentException::class.java) {
                estimate.getConfidenceMargin(DistanceKind.DISTANCE_3D, confidence)
            }
        }
    }

    @Test
    fun getStandardDeviation_clampsTinyNegativeVariance() {
        val estimate = filled()
        estimate.distance3dVariance = -1e-18

        assertEquals(0.0, estimate.distance3dStandardDeviation, 0.0)
    }

    @Test
    fun copyTo_copiesEverything() {
        val estimate = filled()
        val result = DistanceEstimate()

        estimate.copyTo(result)

        assertEquals(10L, result.startTimestamp)
        assertEquals(2_000_000_010L, result.endTimestamp)
        assertTrue(result.isEndMarked)
        assertFalse(result.isValid)
        assertTrue(result.hasCovariance)
        assertTrue(result.isResolved)
        assertEquals(3.0, result.displacement[0], 0.0)
        assertEquals(-4.0, result.displacement[2], 0.0)
        assertEquals(0.5, result.displacementCovariance.covariance[4], 0.0)
        assertEquals(PositionFrame.POSE, result.displacementCovariance.frame)
        for (kind in DistanceKind.values()) {
            assertEquals(estimate.getValue(kind), result.getValue(kind), 0.0)
            assertEquals(estimate.getVariance(kind), result.getVariance(kind), 0.0)
        }
        assertEquals(2.0, result.duration, 1e-12)
    }

    @Test
    fun clear_restoresInitialState() {
        val estimate = filled()

        estimate.clear()

        assertEquals(0L, estimate.startTimestamp)
        assertEquals(0L, estimate.endTimestamp)
        assertFalse(estimate.isEndMarked)
        assertTrue(estimate.isValid)
        assertFalse(estimate.hasCovariance)
        assertFalse(estimate.isResolved)
        assertTrue(estimate.displacement.all { it == 0.0 })
        assertTrue(estimate.displacementCovariance.covariance.all { it == 0.0 })
        assertEquals(PositionFrame.LOCAL_NED, estimate.displacementCovariance.frame)
        for (kind in DistanceKind.values()) {
            assertEquals(0.0, estimate.getValue(kind), 0.0)
            assertTrue(estimate.getVariance(kind).isNaN())
        }
    }

    private fun filled(): DistanceEstimate {
        val estimate = DistanceEstimate()
        estimate.startTimestamp = 10L
        estimate.endTimestamp = 2_000_000_010L
        estimate.isEndMarked = true
        estimate.isValid = false
        estimate.hasCovariance = true
        estimate.isResolved = true
        estimate.displacement[0] = 3.0
        estimate.displacement[1] = 0.0
        estimate.displacement[2] = -4.0
        estimate.displacementCovariance.set(
            doubleArrayOf(0.1, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.2),
            PositionFrame.POSE
        )
        estimate.distance3d = 5.0
        estimate.distance3dVariance = 0.01
        estimate.distanceHorizontal = 4.0
        estimate.distanceHorizontalVariance = 0.04
        estimate.pathLength3d = 7.0
        estimate.pathLength3dVariance = 0.09
        estimate.pathLengthHorizontal = 6.0
        estimate.pathLengthHorizontalVariance = 0.16
        return estimate
    }
}
