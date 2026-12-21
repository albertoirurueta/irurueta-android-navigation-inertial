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
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of the profile of the range updates of [PoseErrorStateKalmanFilter]: the offset state is the one of the pair
 * (`sourceId`, profile) (issue #93).
 */
class PoseErrorStateKalmanFilterRangeProfileTest {

    @Test
    fun updateRange_twoProfilesOfTheSameSource_haveIndependentOffsets() {
        val filter = PoseErrorStateKalmanFilter(1e-6, 1e-4, 1e-8, 1e-9, 0.1, 0.5, 2.0, 0.1, 0.01)
        val states = RangeOffsetStates(4, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        filter.rangeOffsets = states
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        repeat(20) {
            filter.updateRange(1.0, unit, 0.01, false, SOURCE, 0)
            filter.updateRange(-1.0, unit, 0.01, false, SOURCE, 1)
        }

        assertEquals(2, states.occupiedCount)
        val first = filter.rangeOffsetOf(SOURCE, 0)
        val second = filter.rangeOffsetOf(SOURCE, 1)
        assertTrue(first > 0.0)
        assertTrue(second < 0.0)
        assertNotEquals(first, second, 0.1)
        assertEquals(0.0, filter.rangeOffsetOf(SOURCE, 2), 0.0)
        assertEquals(0.0, filter.rangeOffsetOf(RangeOffsetStates.NO_SOURCE, 0), 0.0)
    }

    @Test
    fun rangeInnovationStatistic_usesTheOffsetOfTheProfile() {
        val filter = PoseErrorStateKalmanFilter(1e-6, 1e-4, 1e-8, 1e-9, 0.1, 0.5, 2.0, 0.1, 0.01)
        val states = RangeOffsetStates(4, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        filter.rangeOffsets = states
        states.setPrior(SOURCE, 2.0, 0.01, 1)
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        val withoutOffset = filter.rangeInnovationStatistic(2.0, unit, 0.1, SOURCE, 0)
        val withOffset = filter.rangeInnovationStatistic(2.0, unit, 0.1, SOURCE, 1)

        assertTrue(withOffset < 0.01 * withoutOffset)
    }

    @Test
    fun updateRange_withoutOffsetStateWhileOtherOffsetsExist_keepsTheJointCovarianceConsistent() {
        // a range without offset state is the limit of a range whose offset is known exactly, so both filters
        // must end with the same covariance, the same cross covariance and the same offset of the other source
        val plain = PoseErrorStateKalmanFilter(1e-6, 1e-4, 1e-8, 1e-9, 0.1, 0.5, 2.0, 0.1, 0.01)
        val plainStates = RangeOffsetStates(4, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        plain.rangeOffsets = plainStates
        val reference = PoseErrorStateKalmanFilter(1e-6, 1e-4, 1e-8, 1e-9, 0.1, 0.5, 2.0, 0.1, 0.01)
        val referenceStates = RangeOffsetStates(4, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        reference.rangeOffsets = referenceStates
        referenceStates.setPrior(OTHER, 0.0, 1e-7, 0)
        val unit = doubleArrayOf(0.6, 0.8, 0.0)
        val oblique = doubleArrayOf(0.8, -0.6, 0.0)

        repeat(3) {
            plain.updateRange(1.0, unit, 0.01, false, SOURCE, 0)
            reference.updateRange(1.0, unit, 0.01, false, SOURCE, 0)
        }
        val before = plain.rangeOffsetOf(SOURCE, 0)
        repeat(5) {
            plain.updateRange(0.5, oblique, 0.04, false)
            reference.updateRange(0.5, oblique, 0.04, false, OTHER, 0)
            plain.updateRange(0.3, unit, 0.04, false)
            reference.updateRange(0.3, unit, 0.04, false, OTHER, 0)
        }

        // the offset correlated with the position is corrected by the ranges that do not observe it
        assertNotEquals(before, plain.rangeOffsetOf(SOURCE, 0), 1e-6)
        assertEquals(reference.rangeOffsetOf(SOURCE, 0), plain.rangeOffsetOf(SOURCE, 0), 1e-6)
        val slot = plainStates.findSlot(SOURCE, 0)
        val referenceSlot = referenceStates.findSlot(SOURCE, 0)
        assertEquals(referenceStates.getSigma(referenceSlot, referenceSlot), plainStates.getSigma(slot, slot), 1e-6)
        for (i in 0 until PoseErrorStateKalmanFilter.STATE_SIZE) {
            assertEquals(referenceStates.getCross(i, referenceSlot), plainStates.getCross(i, slot), 1e-6)
            for (j in 0 until PoseErrorStateKalmanFilter.STATE_SIZE) {
                assertEquals(reference.getCovarianceAt(i, j), plain.getCovarianceAt(i, j), 1e-6)
            }
        }
        // and the next range with an offset state still has a positive innovation variance
        assertTrue(plain.rangeInnovationStatistic(0.2, unit, 0.01, SOURCE, 0).isFinite())
    }

    private companion object {
        /** Identifier of the access point used by the tests. */
        const val SOURCE = 5

        /** Identifier of a second access point. */
        const val OTHER = 6
    }
}
