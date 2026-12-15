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
import org.junit.Assert.assertTrue
import org.junit.Test

class RangeOffsetEstimateTest {

    @Test
    fun defaults() {
        val estimate = RangeOffsetEstimate()

        assertEquals(0, estimate.sourceId)
        assertEquals(0.0, estimate.offsetMeters, 0.0)
        assertEquals(0.0, estimate.offsetStandardDeviation, 0.0)
        assertEquals(0, estimate.numUpdates)
        assertFalse(estimate.active)
    }

    @Test
    fun set_storesValues() {
        val estimate = RangeOffsetEstimate()

        estimate.set(4, 1.2, 0.2, 17, true)

        assertEquals(4, estimate.sourceId)
        assertEquals(1.2, estimate.offsetMeters, 0.0)
        assertEquals(0.2, estimate.offsetStandardDeviation, 0.0)
        assertEquals(17, estimate.numUpdates)
        assertTrue(estimate.active)
    }

    @Test
    fun copyFrom_copiesEverything() {
        val a = RangeOffsetEstimate()
        a.set(4, 1.2, 0.2, 17, true)
        val b = RangeOffsetEstimate()

        b.copyFrom(a)

        assertEquals(4, b.sourceId)
        assertEquals(1.2, b.offsetMeters, 0.0)
        assertEquals(0.2, b.offsetStandardDeviation, 0.0)
        assertEquals(17, b.numUpdates)
        assertTrue(b.active)
    }
}
