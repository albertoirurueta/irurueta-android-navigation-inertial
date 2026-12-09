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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class DistanceSettingsTest {

    @Test
    fun defaults_areDocumented() {
        val s = DistanceSettings()
        assertTrue(s.straightLineEnabled)
        assertTrue(s.pathLengthEnabled)
        assertTrue(s.uncertaintyEnabled)
        assertEquals(0.1, s.pathLengthInterval, 0.0)
        assertEquals(0.01, s.minimumSpeed, 0.0)
        assertEquals(3.0, s.resolvedFactor, 0.0)
        assertEquals(0.1, s.updateInterval, 0.0)
        assertTrue(s.isChordMode)
        assertTrue(s.needsAugmentation)
        assertEquals(10, s.augmentedColumnCount)
    }

    @Test
    fun init_invalidPathLengthInterval_throws() {
        for (v in invalidNonNegative) {
            assertThrows(IllegalArgumentException::class.java) {
                DistanceSettings(pathLengthInterval = v)
            }
        }
    }

    @Test
    fun init_invalidMinimumSpeed_throws() {
        for (v in invalidNonNegative) {
            assertThrows(IllegalArgumentException::class.java) {
                DistanceSettings(minimumSpeed = v)
            }
        }
    }

    @Test
    fun init_invalidUpdateInterval_throws() {
        for (v in invalidNonNegative) {
            assertThrows(IllegalArgumentException::class.java) {
                DistanceSettings(updateInterval = v)
            }
        }
    }

    @Test
    fun init_invalidResolvedFactor_throws() {
        for (v in invalidNonNegative + 0.0) {
            assertThrows(IllegalArgumentException::class.java) {
                DistanceSettings(resolvedFactor = v)
            }
        }
    }

    @Test
    fun init_zeroValues_areAccepted() {
        val s = DistanceSettings(pathLengthInterval = 0.0, minimumSpeed = 0.0, updateInterval = 0.0)
        assertFalse(s.isChordMode)
        assertEquals(0.0, s.minimumSpeed, 0.0)
        assertEquals(0.0, s.updateInterval, 0.0)
    }

    @Test
    fun augmentedColumnCount_combinations() {
        assertEquals(
            6,
            DistanceSettings(pathLengthEnabled = false, pathLengthInterval = 0.0)
                .augmentedColumnCount
        )
        assertEquals(
            9,
            DistanceSettings(pathLengthEnabled = false).augmentedColumnCount
        )
        assertEquals(
            1,
            DistanceSettings(straightLineEnabled = false, pathLengthInterval = 0.0)
                .augmentedColumnCount
        )
        assertEquals(
            4,
            DistanceSettings(straightLineEnabled = false).augmentedColumnCount
        )
        assertEquals(7, DistanceSettings(pathLengthInterval = 0.0).augmentedColumnCount)
        assertEquals(10, DistanceSettings().augmentedColumnCount)
    }

    @Test
    fun needsAugmentation_requiresUncertaintyAndOneDistance() {
        assertTrue(DistanceSettings().needsAugmentation)
        assertFalse(DistanceSettings(uncertaintyEnabled = false).needsAugmentation)
        assertFalse(
            DistanceSettings(straightLineEnabled = false, pathLengthEnabled = false)
                .needsAugmentation
        )
        assertTrue(DistanceSettings(pathLengthEnabled = false).needsAugmentation)
        assertTrue(DistanceSettings(straightLineEnabled = false).needsAugmentation)
    }

    @Test
    fun augmentedColumnCount_withoutAugmentation_isZero() {
        assertEquals(0, DistanceSettings(uncertaintyEnabled = false).augmentedColumnCount)
        assertEquals(
            0,
            DistanceSettings(straightLineEnabled = false, pathLengthEnabled = false)
                .augmentedColumnCount
        )
    }

    @Test
    fun copy_changesOnlyGivenFields() {
        val s = DistanceSettings()
        val c = s.copy(minimumSpeed = 0.2)
        assertEquals(0.2, c.minimumSpeed, 0.0)
        assertEquals(s.pathLengthInterval, c.pathLengthInterval, 0.0)
        assertEquals(s.straightLineEnabled, c.straightLineEnabled)
        assertNotEquals(s, c)
        assertEquals(s, c.copy(minimumSpeed = 0.01))
        assertThrows(IllegalArgumentException::class.java) { s.copy(resolvedFactor = -1.0) }
    }

    private companion object {
        val invalidNonNegative = listOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)
    }
}
