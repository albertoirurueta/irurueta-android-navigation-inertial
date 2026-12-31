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
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Tests of [PositionFixProfileSettings] and of the per-profile lookups of [PoseFilterSettings] (issue #115).
 */
class PositionFixProfileSettingsTest {

    @Test
    fun defaults_inheritEverything() {
        val profile = PositionFixProfileSettings()

        assertNull(profile.positionFixGateConfidence)
        assertNull(profile.positionFixGateAction)
        assertNull(profile.positionFixReinitialisationCount)
        assertNull(profile.positionFixNoiseInflation)
        assertNull(profile.minPositionFixIntervalSeconds)
    }

    @Test
    fun constructor_whenBoundaryValues_keepsThem() {
        val profile = PositionFixProfileSettings(
            positionFixReinitialisationCount = 0,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0
        )

        assertEquals(0, profile.positionFixReinitialisationCount)
        assertEquals(1.0, profile.positionFixNoiseInflation)
        assertEquals(0.0, profile.minPositionFixIntervalSeconds)
    }

    @Test
    fun constructor_whenInvalid_throwsIllegalArgumentException() {
        for (confidence in listOf(0.0, 1.0, Double.NaN)) {
            assertThrows(IllegalArgumentException::class.java) {
                PositionFixProfileSettings(positionFixGateConfidence = confidence)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            PositionFixProfileSettings(positionFixReinitialisationCount = -1)
        }
        for (inflation in listOf(0.99, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PositionFixProfileSettings(positionFixNoiseInflation = inflation)
            }
        }
        for (interval in listOf(-0.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PositionFixProfileSettings(minPositionFixIntervalSeconds = interval)
            }
        }
    }

    @Test
    fun settings_withoutProfiles_everyProfileUsesTheDefaultValues() {
        val settings = PoseFilterSettings()

        assertEquals(emptyList<PositionFixProfileSettings>(), settings.positionFixProfiles)
        for (profile in -1..3) {
            assertUsesDefaults(settings, profile)
        }
    }

    @Test
    fun settings_withProfiles_theElementOverridesOnlyWhatItSets() {
        val settings = PoseFilterSettings(
            positionFixGateConfidence = 0.95,
            positionFixNoiseInflation = 2.0,
            positionFixProfiles = listOf(
                PositionFixProfileSettings(
                    positionFixGateAction = PositionFixGateAction.INFLATE,
                    minPositionFixIntervalSeconds = 0.0
                ),
                PositionFixProfileSettings(
                    positionFixGateConfidence = 0.9,
                    positionFixReinitialisationCount = 2,
                    positionFixNoiseInflation = 4.0
                )
            )
        )

        assertUsesDefaults(settings, 0)
        assertEquals(0.95, settings.positionFixGateConfidenceOf(1), 0.0)
        assertEquals(PositionFixGateAction.INFLATE, settings.positionFixGateActionOf(1))
        assertEquals(
            PoseFilterSettings.DEFAULT_POSITION_FIX_REINITIALISATION_COUNT,
            settings.positionFixReinitialisationCountOf(1)
        )
        assertEquals(2.0, settings.positionFixNoiseInflationOf(1), 0.0)
        assertEquals(0.0, settings.minPositionFixIntervalSecondsOf(1), 0.0)
        assertEquals(0.9, settings.positionFixGateConfidenceOf(2), 0.0)
        assertEquals(PoseFilterSettings.DEFAULT_POSITION_FIX_GATE_ACTION, settings.positionFixGateActionOf(2))
        assertEquals(2, settings.positionFixReinitialisationCountOf(2))
        assertEquals(4.0, settings.positionFixNoiseInflationOf(2), 0.0)
        assertEquals(
            PoseFilterSettings.DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS,
            settings.minPositionFixIntervalSecondsOf(2),
            0.0
        )
        // a profile without element and a negative one use the default values
        assertUsesDefaults(settings, 3)
        assertUsesDefaults(settings, -1)
    }

    @Test
    fun copy_keepsThePositionFixProfiles() {
        val profiles = listOf(PositionFixProfileSettings(positionFixNoiseInflation = 3.0))

        val settings = PoseFilterSettings(positionFixProfiles = profiles).copy(gyroscopeNoisePsd = 1e-6)

        assertEquals(profiles, settings.positionFixProfiles)
    }

    private fun assertUsesDefaults(settings: PoseFilterSettings, profile: Int) {
        assertEquals(settings.positionFixGateConfidence, settings.positionFixGateConfidenceOf(profile), 0.0)
        assertEquals(settings.positionFixGateAction, settings.positionFixGateActionOf(profile))
        assertEquals(
            settings.positionFixReinitialisationCount,
            settings.positionFixReinitialisationCountOf(profile)
        )
        assertEquals(settings.positionFixNoiseInflation, settings.positionFixNoiseInflationOf(profile), 0.0)
        assertEquals(
            settings.minPositionFixIntervalSeconds,
            settings.minPositionFixIntervalSecondsOf(profile),
            0.0
        )
    }
}
