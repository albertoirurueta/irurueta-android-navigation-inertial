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
import org.junit.Assert.assertThrows
import org.junit.Test

/**
 * Tests of the range settings of [PoseFilterSettings] (issue #60).
 */
class PoseFilterSettingsRangeTest {

    @Test
    fun defaults_haveDocumentedRangeValues() {
        val settings = PoseFilterSettings()

        assertEquals(RangeUpdateMode.FIXES, settings.rangeUpdateMode)
        assertEquals(0.999, settings.rangeGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.REJECT, settings.rangeGateAction)
        assertEquals(3.0, settings.positiveRangeInnovationInflation, 0.0)
        assertEquals(0.05, settings.minRangeDistanceMeters, 0.0)
        assertEquals(2.5, settings.rangeNoiseInflation, 0.0)
        assertEquals(8, settings.maxRangeOffsetSlots)
        assertEquals(RangeOffsetModel.NONE, settings.rangeOffsetModel)
        assertEquals(3.0, settings.rangeOffsetInitialSd, 0.0)
        assertEquals(1e-2, settings.rangeOffsetProcessNoise, 0.0)
        assertEquals(300.0, settings.rangeOffsetTimeConstantSeconds, 0.0)
        assertEquals(4, settings.rangeReinitialisationCount)
        assertEquals(0.4, settings.rangeAccelerationNoisePsd, 0.0)
    }

    @Test
    fun constructor_whenCustomValues_storesThemAndCopyKeepsThem() {
        val settings = PoseFilterSettings(
            rangeUpdateMode = RangeUpdateMode.BOTH,
            rangeGateConfidence = 0.95,
            rangeGateAction = PositionFixGateAction.INFLATE,
            positiveRangeInnovationInflation = 3.0,
            minRangeDistanceMeters = 0.0,
            rangeNoiseInflation = 1.5,
            maxRangeOffsetSlots = 0,
            rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV,
            rangeOffsetInitialSd = 2.0,
            rangeOffsetProcessNoise = 0.0,
            rangeOffsetTimeConstantSeconds = 10.0,
            rangeReinitialisationCount = 0,
            rangeAccelerationNoisePsd = 0.0
        )

        val copy = settings.copy(gyroscopeNoisePsd = 2e-7)

        assertEquals(RangeUpdateMode.BOTH, copy.rangeUpdateMode)
        assertEquals(0.95, copy.rangeGateConfidence, 0.0)
        assertEquals(PositionFixGateAction.INFLATE, copy.rangeGateAction)
        assertEquals(3.0, copy.positiveRangeInnovationInflation, 0.0)
        assertEquals(0.0, copy.minRangeDistanceMeters, 0.0)
        assertEquals(1.5, copy.rangeNoiseInflation, 0.0)
        assertEquals(0, copy.maxRangeOffsetSlots)
        assertEquals(RangeOffsetModel.GAUSS_MARKOV, copy.rangeOffsetModel)
        assertEquals(2.0, copy.rangeOffsetInitialSd, 0.0)
        assertEquals(0.0, copy.rangeOffsetProcessNoise, 0.0)
        assertEquals(10.0, copy.rangeOffsetTimeConstantSeconds, 0.0)
        assertEquals(0, copy.rangeReinitialisationCount)
        assertEquals(0.0, copy.rangeAccelerationNoisePsd, 0.0)
    }

    @Test
    fun constructor_whenGateConfidenceIsNotInOpenUnitInterval_throwsIllegalArgumentException() {
        for (invalid in doubleArrayOf(0.0, 1.0, -0.1, 1.1, Double.NaN)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeGateConfidence = invalid)
            }
        }
    }

    @Test
    fun constructor_whenInflationIsBelowOneOrNotFinite_throwsIllegalArgumentException() {
        for (invalid in doubleArrayOf(0.99, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(positiveRangeInnovationInflation = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeNoiseInflation = invalid)
            }
        }
    }

    @Test
    fun constructor_whenNonNegativeValueIsNegativeOrNotFinite_throwsIllegalArgumentException() {
        for (invalid in doubleArrayOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(minRangeDistanceMeters = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeOffsetProcessNoise = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeAccelerationNoisePsd = invalid)
            }
        }
    }

    @Test
    fun constructor_whenPositiveValueIsNotPositiveOrNotFinite_throwsIllegalArgumentException() {
        for (invalid in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeOffsetInitialSd = invalid)
            }
            assertThrows(IllegalArgumentException::class.java) {
                PoseFilterSettings(rangeOffsetTimeConstantSeconds = invalid)
            }
        }
    }

    @Test
    fun constructor_whenNegativeSlotCount_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings(maxRangeOffsetSlots = -1)
        }
    }

    @Test
    fun constructor_whenNegativeReinitialisationCount_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            PoseFilterSettings(rangeReinitialisationCount = -1)
        }
    }
}
