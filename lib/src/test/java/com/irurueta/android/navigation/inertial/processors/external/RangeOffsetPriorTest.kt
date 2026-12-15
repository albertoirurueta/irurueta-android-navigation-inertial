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

class RangeOffsetPriorTest {

    @Test
    fun defaults() {
        val prior = RangeOffsetPrior()

        assertEquals(0, prior.sourceId)
        assertEquals(0.0, prior.offsetMeters, 0.0)
        assertEquals(1.0, prior.offsetStandardDeviation, 0.0)
        assertTrue(prior.isValid())
    }

    @Test
    fun set_storesValues() {
        val prior = RangeOffsetPrior()

        prior.set(3, 1.5, 0.3)

        assertEquals(3, prior.sourceId)
        assertEquals(1.5, prior.offsetMeters, 0.0)
        assertEquals(0.3, prior.offsetStandardDeviation, 0.0)
    }

    @Test
    fun copyFrom_copiesEverything() {
        val a = RangeOffsetPrior()
        a.set(3, 1.5, 0.3)
        val b = RangeOffsetPrior()

        b.copyFrom(a)

        assertEquals(3, b.sourceId)
        assertEquals(1.5, b.offsetMeters, 0.0)
        assertEquals(0.3, b.offsetStandardDeviation, 0.0)
    }

    @Test
    fun isValid_checksOffsetAndStandardDeviation() {
        val prior = RangeOffsetPrior()

        prior.set(1, Double.NaN, 0.3)
        assertFalse(prior.isValid())
        prior.set(1, 1.0, 0.0)
        assertFalse(prior.isValid())
        prior.set(1, 1.0, -1.0)
        assertFalse(prior.isValid())
        prior.set(1, 1.0, Double.POSITIVE_INFINITY)
        assertFalse(prior.isValid())
        prior.set(1, -1.0, 0.1)
        assertTrue(prior.isValid())
    }
}
