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
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * Tests of the `profile` of [RangeMeasurement], [RangeOffsetPrior] and [RangeOffsetEstimate] (issue #93).
 */
class RangeProfileFieldsTest {

    @Test
    fun rangeMeasurement_profileIsZeroByDefaultAndSetResetsIt() {
        val range = RangeMeasurement()
        assertEquals(0, range.profile)

        range.set(1L, 2, 3.0, 0.5, 1.0, 2.0)
        range.setProfile(4)
        assertEquals(4, range.profile)

        range.set(2L, 2, 3.0, 0.5, 1.0, 2.0)
        assertEquals(0, range.profile)
    }

    @Test
    fun rangeMeasurement_setProfile_whenNegative_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) { RangeMeasurement().setProfile(-1) }
    }

    @Test
    fun rangeMeasurement_copyFromCopiesTheProfile() {
        val a = RangeMeasurement()
        a.set(1L, 2, 3.0, 0.5, 1.0, 2.0)
        a.setProfile(3)
        val b = RangeMeasurement()

        b.copyFrom(a)

        assertEquals(3, b.profile)
    }

    @Test
    fun rangeOffsetPrior_profile_isStoredCopiedAndChecked() {
        val prior = RangeOffsetPrior()
        assertEquals(0, prior.profile)

        prior.set(3, 1.5, 0.3, 2)
        val copy = RangeOffsetPrior()
        copy.copyFrom(prior)

        assertEquals(2, prior.profile)
        assertEquals(2, copy.profile)
        assertTrue(prior.isValid())
        prior.set(3, 1.5, 0.3, -1)
        assertFalse(prior.isValid())
    }

    @Test
    fun rangeOffsetEstimate_profile_isStoredAndCopied() {
        val estimate = RangeOffsetEstimate()
        assertEquals(0, estimate.profile)

        estimate.set(3, 1.5, 0.3, 4, true, 2)
        val copy = RangeOffsetEstimate()
        copy.copyFrom(estimate)

        assertEquals(2, estimate.profile)
        assertEquals(2, copy.profile)
        estimate.set(3, 1.5, 0.3, 4, true)
        assertEquals(0, estimate.profile)
    }
}
