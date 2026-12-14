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

package com.irurueta.android.navigation.inertial.processors.external

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of [HeadingAidingSettings] (default values, validation of each value and `copy`) and of the
 * values of [HeadingAidingState].
 */
class HeadingAidingSettingsTest {

    @Test
    fun defaults_areDocumented() {
        val s = HeadingAidingSettings()
        assertEquals(8.0, s.initDistanceMeters, 0.0)
        assertEquals(0.5, s.maxInitialYawStandardDeviationRad, 0.0)
        assertEquals(32, s.initBufferCapacity)
        assertEquals(30.0, s.aidingTimeoutSeconds, 0.0)
        assertFalse(s.estimateHeadingDrift)
        assertFalse(s.useMagneticHeading)
        assertEquals(0.35, s.magneticHeadingStandardDeviationRad, 0.0)
        assertFalse(s.alignmentKnown)
        assertEquals(0.05, s.knownYawStandardDeviationRad, 0.0)
        assertEquals(1.0, s.knownPositionStandardDeviationMeters, 0.0)
    }

    @Test
    fun defaults_matchConstants() {
        val s = HeadingAidingSettings()
        assertEquals(HeadingAidingSettings.DEFAULT_INIT_DISTANCE_METERS, s.initDistanceMeters, 0.0)
        assertEquals(
            HeadingAidingSettings.DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD,
            s.maxInitialYawStandardDeviationRad,
            0.0
        )
        assertEquals(HeadingAidingSettings.DEFAULT_INIT_BUFFER_CAPACITY, s.initBufferCapacity)
        assertEquals(
            HeadingAidingSettings.DEFAULT_AIDING_TIMEOUT_SECONDS,
            s.aidingTimeoutSeconds,
            0.0
        )
        assertEquals(
            HeadingAidingSettings.DEFAULT_ESTIMATE_HEADING_DRIFT,
            s.estimateHeadingDrift
        )
        assertEquals(HeadingAidingSettings.DEFAULT_USE_MAGNETIC_HEADING, s.useMagneticHeading)
        assertEquals(
            HeadingAidingSettings.DEFAULT_MAGNETIC_HEADING_STANDARD_DEVIATION_RAD,
            s.magneticHeadingStandardDeviationRad,
            0.0
        )
        assertEquals(HeadingAidingSettings.DEFAULT_ALIGNMENT_KNOWN, s.alignmentKnown)
        assertEquals(
            HeadingAidingSettings.DEFAULT_KNOWN_YAW_STANDARD_DEVIATION_RAD,
            s.knownYawStandardDeviationRad,
            0.0
        )
        assertEquals(
            HeadingAidingSettings.DEFAULT_KNOWN_POSITION_STANDARD_DEVIATION_METERS,
            s.knownPositionStandardDeviationMeters,
            0.0
        )
        assertEquals(3, HeadingAidingSettings.MIN_INIT_BUFFER_CAPACITY)
    }

    @Test
    fun init_invalidInitDistanceMeters_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(initDistanceMeters = v)
            }
        }
    }

    @Test
    fun init_invalidMaxInitialYawStandardDeviationRad_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(maxInitialYawStandardDeviationRad = v)
            }
        }
    }

    @Test
    fun init_invalidInitBufferCapacity_throws() {
        for (v in listOf(2, 1, 0, -1, Int.MIN_VALUE)) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(initBufferCapacity = v)
            }
        }
    }

    @Test
    fun init_minimumInitBufferCapacity_isAccepted() {
        assertEquals(3, HeadingAidingSettings(initBufferCapacity = 3).initBufferCapacity)
    }

    @Test
    fun init_invalidAidingTimeoutSeconds_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(aidingTimeoutSeconds = v)
            }
        }
    }

    @Test
    fun init_invalidMagneticHeadingStandardDeviationRad_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(magneticHeadingStandardDeviationRad = v)
            }
        }
    }

    @Test
    fun init_invalidKnownYawStandardDeviationRad_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(knownYawStandardDeviationRad = v)
            }
        }
    }

    @Test
    fun init_invalidKnownPositionStandardDeviationMeters_throws() {
        for (v in invalidPositive) {
            assertThrows(IllegalArgumentException::class.java) {
                HeadingAidingSettings(knownPositionStandardDeviationMeters = v)
            }
        }
    }

    @Test
    fun init_validValues_areKept() {
        val s = HeadingAidingSettings(
            initDistanceMeters = 5.0,
            maxInitialYawStandardDeviationRad = 0.3,
            initBufferCapacity = 16,
            aidingTimeoutSeconds = 10.0,
            estimateHeadingDrift = true,
            useMagneticHeading = true,
            magneticHeadingStandardDeviationRad = 0.2,
            alignmentKnown = true,
            knownYawStandardDeviationRad = 0.26,
            knownPositionStandardDeviationMeters = 2.0
        )
        assertEquals(5.0, s.initDistanceMeters, 0.0)
        assertEquals(0.3, s.maxInitialYawStandardDeviationRad, 0.0)
        assertEquals(16, s.initBufferCapacity)
        assertEquals(10.0, s.aidingTimeoutSeconds, 0.0)
        assertTrue(s.estimateHeadingDrift)
        assertTrue(s.useMagneticHeading)
        assertEquals(0.2, s.magneticHeadingStandardDeviationRad, 0.0)
        assertTrue(s.alignmentKnown)
        assertEquals(0.26, s.knownYawStandardDeviationRad, 0.0)
        assertEquals(2.0, s.knownPositionStandardDeviationMeters, 0.0)
    }

    @Test
    fun copy_changesOnlyGivenFields() {
        val s = HeadingAidingSettings()
        val c = s.copy(initDistanceMeters = 5.0, estimateHeadingDrift = true)
        assertEquals(5.0, c.initDistanceMeters, 0.0)
        assertTrue(c.estimateHeadingDrift)
        assertEquals(s.maxInitialYawStandardDeviationRad, c.maxInitialYawStandardDeviationRad, 0.0)
        assertEquals(s.initBufferCapacity, c.initBufferCapacity)
        assertEquals(s.aidingTimeoutSeconds, c.aidingTimeoutSeconds, 0.0)
        assertEquals(s.alignmentKnown, c.alignmentKnown)
        assertNotEquals(s, c)
        assertEquals(s, c.copy(initDistanceMeters = 8.0, estimateHeadingDrift = false))
        assertEquals(s.hashCode(), HeadingAidingSettings().hashCode())
        assertThrows(IllegalArgumentException::class.java) { s.copy(aidingTimeoutSeconds = -1.0) }
        assertThrows(IllegalArgumentException::class.java) { s.copy(initBufferCapacity = 2) }
    }

    @Test
    fun headingAidingState_hasThreeStatesInOrder() {
        assertEquals(
            listOf(
                HeadingAidingState.UNALIGNED,
                HeadingAidingState.ALIGNED,
                HeadingAidingState.LOST
            ),
            HeadingAidingState.entries
        )
        assertEquals(HeadingAidingState.LOST, HeadingAidingState.valueOf("LOST"))
    }

    private companion object {
        /**
         * Values rejected by the settings that must be positive and finite: zero, a negative value,
         * `NaN` and both infinities.
         */
        val invalidPositive = listOf(
            0.0,
            -1.0,
            Double.NaN,
            Double.POSITIVE_INFINITY,
            Double.NEGATIVE_INFINITY
        )
    }
}
