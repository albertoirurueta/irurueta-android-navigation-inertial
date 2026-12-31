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
import org.junit.Test

/**
 * Tests of [PositionFixCounts] (issue #115).
 */
class PositionFixCountsTest {

    @Test
    fun constructor_setsZeros() {
        val counts = PositionFixCounts()

        assertEquals(0, counts.profile)
        assertEquals(0, counts.applied)
        assertEquals(0, counts.skipped)
        assertEquals(0, counts.rejected)
        assertEquals(0, counts.inflated)
        assertEquals(0, counts.reinitialisations)
    }

    @Test
    fun internalSetters_setEveryValue() {
        val counts = PositionFixCounts()

        counts.profile = 1
        counts.applied = 2
        counts.skipped = 3
        counts.rejected = 4
        counts.inflated = 5
        counts.reinitialisations = 6

        assertEquals(1, counts.profile)
        assertEquals(2, counts.applied)
        assertEquals(3, counts.skipped)
        assertEquals(4, counts.rejected)
        assertEquals(5, counts.inflated)
        assertEquals(6, counts.reinitialisations)
    }
}
