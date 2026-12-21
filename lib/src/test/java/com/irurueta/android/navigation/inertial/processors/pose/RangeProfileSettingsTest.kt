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
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Tests of [RangeProfileSettings] and of the per-profile lookups of [PoseFilterSettings] (issue #93).
 */
class RangeProfileSettingsTest {

    @Test
    fun defaults_inheritEverything() {
        val profile = RangeProfileSettings()

        assertNull(profile.rangeNoiseInflation)
        assertNull(profile.positiveRangeInnovationInflation)
        assertNull(profile.rangeGateConfidence)
        assertNull(profile.rangeOffsetModel)
        assertNull(profile.countsForReinitialisation)
    }

    @Test
    fun rangeCountsForReinitialisationOf_isTrueUnlessTheProfileSaysOtherwise() {
        val settings = PoseFilterSettings(
            rangeProfiles = listOf(RangeProfileSettings(), RangeProfileSettings(countsForReinitialisation = false))
        )

        assertTrue(settings.rangeCountsForReinitialisationOf(0))
        assertTrue(settings.rangeCountsForReinitialisationOf(1))
        assertFalse(settings.rangeCountsForReinitialisationOf(2))
        assertTrue(settings.rangeCountsForReinitialisationOf(3))
    }

    @Test
    fun constructor_whenInvalid_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) { RangeProfileSettings(rangeNoiseInflation = 0.5) }
        assertThrows(IllegalArgumentException::class.java) { RangeProfileSettings(rangeNoiseInflation = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) {
            RangeProfileSettings(positiveRangeInnovationInflation = 0.99)
        }
        assertThrows(IllegalArgumentException::class.java) {
            RangeProfileSettings(positiveRangeInnovationInflation = Double.POSITIVE_INFINITY)
        }
        assertThrows(IllegalArgumentException::class.java) { RangeProfileSettings(rangeGateConfidence = 0.0) }
        assertThrows(IllegalArgumentException::class.java) { RangeProfileSettings(rangeGateConfidence = 1.0) }
    }

    @Test
    fun settings_withoutProfiles_everyProfileUsesTheDefaultValues() {
        val settings = PoseFilterSettings(rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV)

        assertEquals(emptyList<RangeProfileSettings>(), settings.rangeProfiles)
        for (profile in 0..3) {
            assertEquals(settings.rangeNoiseInflation, settings.rangeNoiseInflationOf(profile), 0.0)
            assertEquals(
                settings.positiveRangeInnovationInflation, settings.positiveRangeInnovationInflationOf(profile), 0.0
            )
            assertEquals(settings.rangeGateConfidence, settings.rangeGateConfidenceOf(profile), 0.0)
            assertEquals(RangeOffsetModel.GAUSS_MARKOV, settings.rangeOffsetModelOf(profile))
        }
    }

    @Test
    fun settings_withProfiles_theElementOverridesOnlyWhatItSets() {
        val settings = PoseFilterSettings(
            rangeProfiles = listOf(
                RangeProfileSettings(rangeNoiseInflation = 8.0, rangeOffsetModel = RangeOffsetModel.NONE),
                RangeProfileSettings(positiveRangeInnovationInflation = 5.0, rangeGateConfidence = 0.9)
            ),
            rangeOffsetModel = RangeOffsetModel.RANDOM_CONSTANT
        )

        assertEquals(PoseFilterSettings.DEFAULT_RANGE_NOISE_INFLATION, settings.rangeNoiseInflationOf(0), 0.0)
        assertEquals(8.0, settings.rangeNoiseInflationOf(1), 0.0)
        assertEquals(PoseFilterSettings.DEFAULT_RANGE_NOISE_INFLATION, settings.rangeNoiseInflationOf(2), 0.0)
        assertEquals(PoseFilterSettings.DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION, settings.positiveRangeInnovationInflationOf(1), 0.0)
        assertEquals(5.0, settings.positiveRangeInnovationInflationOf(2), 0.0)
        assertEquals(PoseFilterSettings.DEFAULT_RANGE_GATE_CONFIDENCE, settings.rangeGateConfidenceOf(1), 0.0)
        assertEquals(0.9, settings.rangeGateConfidenceOf(2), 0.0)
        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, settings.rangeOffsetModelOf(0))
        assertEquals(RangeOffsetModel.NONE, settings.rangeOffsetModelOf(1))
        assertEquals(RangeOffsetModel.RANDOM_CONSTANT, settings.rangeOffsetModelOf(2))
        // a profile without element and a negative one use the default values
        assertEquals(PoseFilterSettings.DEFAULT_RANGE_NOISE_INFLATION, settings.rangeNoiseInflationOf(3), 0.0)
        assertEquals(PoseFilterSettings.DEFAULT_RANGE_NOISE_INFLATION, settings.rangeNoiseInflationOf(-1), 0.0)
    }

    @Test
    fun estimatesAnyRangeOffset_looksAtTheDefaultAndTheProfiles() {
        assertEquals(false, PoseFilterSettings().estimatesAnyRangeOffset())
        assertEquals(true, PoseFilterSettings(rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV).estimatesAnyRangeOffset())
        val onlyProfile = PoseFilterSettings(
            rangeProfiles = listOf(RangeProfileSettings(), RangeProfileSettings(rangeOffsetModel = RangeOffsetModel.RANDOM_CONSTANT))
        )
        assertEquals(true, onlyProfile.estimatesAnyRangeOffset())
        val none = PoseFilterSettings(
            rangeProfiles = listOf(RangeProfileSettings(rangeOffsetModel = RangeOffsetModel.NONE))
        )
        assertEquals(false, none.estimatesAnyRangeOffset())
    }
}
