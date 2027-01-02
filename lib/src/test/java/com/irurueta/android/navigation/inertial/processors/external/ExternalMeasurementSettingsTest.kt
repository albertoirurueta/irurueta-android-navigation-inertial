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
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class ExternalMeasurementSettingsTest {

    @Test
    fun defaults_areDocumented() {
        val s = ExternalMeasurementSettings()
        assertEquals(32, s.queueCapacity)
        assertEquals(2.0, s.historyWindowSeconds, 0.0)
        assertEquals(0.002, s.historyMinIntervalSeconds, 0.0)
        assertEquals(1.0, s.maxFutureSeconds, 0.0)
        assertFalse(s.createGeoReferenceFromFirstFix)
        assertNull(s.reanchoringDistanceMeters)
        assertEquals(
            1120.0,
            ExternalMeasurementSettings.DEFAULT_REANCHORING_DISTANCE_METERS,
            0.0
        )
    }

    @Test
    fun createGeoReferenceFromFirstFix_canBeEnabled() {
        val s = ExternalMeasurementSettings(createGeoReferenceFromFirstFix = true)
        assertTrue(s.createGeoReferenceFromFirstFix)
        assertEquals(32, s.queueCapacity)
    }

    @Test
    fun copy_changesOnlyGivenValue() {
        val s = ExternalMeasurementSettings().copy(queueCapacity = 8)
        assertEquals(8, s.queueCapacity)
        assertEquals(2.0, s.historyWindowSeconds, 0.0)
    }

    @Test
    fun reanchoringDistance_withGeoReferenceFromFirstFix_isKept() {
        val s = ExternalMeasurementSettings(
            createGeoReferenceFromFirstFix = true,
            reanchoringDistanceMeters =
                ExternalMeasurementSettings.DEFAULT_REANCHORING_DISTANCE_METERS
        )
        assertEquals(1120.0, requireNotNull(s.reanchoringDistanceMeters), 0.0)
        assertNull(s.copy(reanchoringDistanceMeters = null).reanchoringDistanceMeters)
    }

    @Test
    fun reanchoringDistance_withoutGeoReferenceFromFirstFix_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            ExternalMeasurementSettings(reanchoringDistanceMeters = 900.0)
        }
    }

    @Test
    fun reanchoringDistance_notFiniteOrNotPositive_throws() {
        for (v in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                ExternalMeasurementSettings(
                    createGeoReferenceFromFirstFix = true,
                    reanchoringDistanceMeters = v
                )
            }
        }
    }

    @Test
    fun queueCapacity_notPositive_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            ExternalMeasurementSettings(queueCapacity = 0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            ExternalMeasurementSettings(queueCapacity = -1)
        }
    }

    @Test
    fun doubles_notFiniteOrNotPositive_throw() {
        for (v in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                ExternalMeasurementSettings(historyWindowSeconds = v)
            }
            assertThrows(IllegalArgumentException::class.java) {
                ExternalMeasurementSettings(historyMinIntervalSeconds = v)
            }
            assertThrows(IllegalArgumentException::class.java) {
                ExternalMeasurementSettings(maxFutureSeconds = v)
            }
        }
    }
}
