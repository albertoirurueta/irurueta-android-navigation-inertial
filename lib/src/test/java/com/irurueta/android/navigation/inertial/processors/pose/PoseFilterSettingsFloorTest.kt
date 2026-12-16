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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of the floor constraint settings of [PoseFilterSettings] (issue #61).
 */
class PoseFilterSettingsFloorTest {

    @Test
    fun constructor_whenDefaultValues_hasTheConstraintOff() {
        val settings = PoseFilterSettings()

        assertFalse(settings.floorConstraintEnabled)
        assertEquals(0.2, settings.floorHeightNoiseStandardDeviation, 0.0)
        assertFalse(settings.floorVerticalVelocityUpdateEnabled)
        assertEquals(0.05, settings.floorVerticalVelocityNoiseStandardDeviation, 0.0)
        assertEquals(0.99, settings.floorGateConfidence, 0.0)
        assertEquals(0.3, settings.floorChangeVelocityThresholdMetersPerSecond, 0.0)
        assertEquals(0.5, settings.floorChangeHeightThresholdMeters, 0.0)
        assertEquals(2.0, settings.floorChangeWindowSeconds, 0.0)
        assertEquals(1.0, settings.floorChangeSettleSeconds, 0.0)
    }

    @Test
    fun defaults_whenRead_matchTheConstants() {
        val settings = PoseFilterSettings()

        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION,
            settings.floorHeightNoiseStandardDeviation, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_VERTICAL_VELOCITY_NOISE_STANDARD_DEVIATION,
            settings.floorVerticalVelocityNoiseStandardDeviation, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_GATE_CONFIDENCE, settings.floorGateConfidence, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND,
            settings.floorChangeVelocityThresholdMetersPerSecond, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS,
            settings.floorChangeHeightThresholdMeters, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_WINDOW_SECONDS,
            settings.floorChangeWindowSeconds, 0.0
        )
        assertEquals(
            PoseFilterSettings.DEFAULT_FLOOR_CHANGE_SETTLE_SECONDS,
            settings.floorChangeSettleSeconds, 0.0
        )
    }

    @Test
    fun constructor_whenValidValues_keepsThem() {
        val settings = PoseFilterSettings(
            floorConstraintEnabled = true,
            floorHeightNoiseStandardDeviation = 0.1,
            floorVerticalVelocityUpdateEnabled = true,
            floorVerticalVelocityNoiseStandardDeviation = 0.02,
            floorGateConfidence = 0.95,
            floorChangeVelocityThresholdMetersPerSecond = 0.4,
            floorChangeHeightThresholdMeters = 0.8,
            floorChangeWindowSeconds = 3.0,
            floorChangeSettleSeconds = 0.0
        )

        assertTrue(settings.floorConstraintEnabled)
        assertEquals(0.1, settings.floorHeightNoiseStandardDeviation, 0.0)
        assertTrue(settings.floorVerticalVelocityUpdateEnabled)
        assertEquals(0.02, settings.floorVerticalVelocityNoiseStandardDeviation, 0.0)
        assertEquals(0.95, settings.floorGateConfidence, 0.0)
        assertEquals(0.4, settings.floorChangeVelocityThresholdMetersPerSecond, 0.0)
        assertEquals(0.8, settings.floorChangeHeightThresholdMeters, 0.0)
        assertEquals(3.0, settings.floorChangeWindowSeconds, 0.0)
        assertEquals(0.0, settings.floorChangeSettleSeconds, 0.0)
    }

    @Test
    fun constructor_whenInvalidFloorHeightNoise_throws() {
        for (value in strictlyPositiveViolations()) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorHeightNoiseStandardDeviation = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorVerticalVelocityNoise_throws() {
        for (value in strictlyPositiveViolations()) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorVerticalVelocityNoiseStandardDeviation = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorGateConfidence_throws() {
        for (value in doubleArrayOf(0.0, 1.0, -0.1, 1.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorGateConfidence = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorChangeVelocityThreshold_throws() {
        for (value in strictlyPositiveViolations()) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorChangeVelocityThresholdMetersPerSecond = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorChangeHeightThreshold_throws() {
        for (value in strictlyPositiveViolations()) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorChangeHeightThresholdMeters = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorChangeWindow_throws() {
        for (value in strictlyPositiveViolations()) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorChangeWindowSeconds = value)
            }
        }
    }

    @Test
    fun constructor_whenInvalidFloorChangeSettle_throws() {
        for (value in doubleArrayOf(-0.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(floorChangeSettleSeconds = value)
            }
        }
    }

    @Test
    fun copy_whenFloorFieldsChanged_keepsTheOthers() {
        val original = PoseFilterSettings(rangeNoiseInflation = 3.0)

        val copy = original.copy(
            floorConstraintEnabled = true,
            floorHeightNoiseStandardDeviation = 0.3
        )

        assertTrue(copy.floorConstraintEnabled)
        assertEquals(0.3, copy.floorHeightNoiseStandardDeviation, 0.0)
        assertEquals(3.0, copy.rangeNoiseInflation, 0.0)
        assertEquals(original.floorChangeWindowSeconds, copy.floorChangeWindowSeconds, 0.0)
        assertFalse(original.floorConstraintEnabled)
    }

    @Test
    fun copy_whenInvalidFloorField_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings().copy(floorGateConfidence = 1.0)
        }
    }

    @Test
    fun equals_whenFloorFieldsDiffer_isNotEqual() {
        val base = PoseFilterSettings()

        assertEquals(base, PoseFilterSettings())
        assertEquals(base.hashCode(), PoseFilterSettings().hashCode())
        assertNotEquals(base, base.copy(floorConstraintEnabled = true))
        assertNotEquals(base, base.copy(floorHeightNoiseStandardDeviation = 0.3))
        assertNotEquals(base, base.copy(floorVerticalVelocityUpdateEnabled = true))
        assertNotEquals(base, base.copy(floorVerticalVelocityNoiseStandardDeviation = 0.1))
        assertNotEquals(base, base.copy(floorGateConfidence = 0.9))
        assertNotEquals(base, base.copy(floorChangeVelocityThresholdMetersPerSecond = 0.1))
        assertNotEquals(base, base.copy(floorChangeHeightThresholdMeters = 1.0))
        assertNotEquals(base, base.copy(floorChangeWindowSeconds = 5.0))
        assertNotEquals(base, base.copy(floorChangeSettleSeconds = 2.0))
    }

    private fun strictlyPositiveViolations() =
        doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)
}
