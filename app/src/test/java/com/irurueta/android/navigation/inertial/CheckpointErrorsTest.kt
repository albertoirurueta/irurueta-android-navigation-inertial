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

package com.irurueta.android.navigation.inertial

import com.irurueta.android.navigation.inertial.CheckpointErrors.Source
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

class CheckpointErrorsTest {

    @Test
    fun empty_statisticsAreZero() {
        val errors = CheckpointErrors()

        for (s in Source.values()) {
            assertEquals(0, errors.count(s))
            assertEquals(0.0, errors.rms(s), 0.0)
            assertEquals(0.0, errors.maximum(s), 0.0)
            assertEquals(0.0, errors.percentile95(s), 0.0)
            assertEquals(0, errors.errors(s).size)
        }
    }

    @Test
    fun add_handComputedCase() {
        val errors = CheckpointErrors()

        errors.add(Source.WIFI, doubleArrayOf(3.0, 4.0, 9.0), doubleArrayOf(0.0, 0.0))
        errors.add(Source.WIFI, 1.0, 0.0, 1.0, 0.0)
        errors.add(Source.FUSED, 0.0, 1.0, 0.0, 0.0)

        assertEquals(2, errors.count(Source.WIFI))
        assertArrayEquals(doubleArrayOf(5.0, 0.0), errors.errors(Source.WIFI), 1e-12)
        assertEquals(Math.sqrt(12.5), errors.rms(Source.WIFI), 1e-12)
        assertEquals(5.0, errors.maximum(Source.WIFI), 0.0)
        assertEquals(1, errors.count(Source.FUSED))
        assertEquals(1.0, errors.rms(Source.FUSED), 1e-12)
    }

    @Test
    fun percentile_interpolatesLikeMetrics() {
        val errors = CheckpointErrors()
        // errors 4, 1, 3, 2 on the x axis; sorted 1, 2, 3, 4
        for (v in doubleArrayOf(4.0, 1.0, 3.0, 2.0)) {
            errors.add(Source.FUSED, v, 0.0, 0.0, 0.0)
        }

        assertEquals(1.0, errors.percentile(Source.FUSED, 0.0), 1e-12)
        assertEquals(2.5, errors.percentile(Source.FUSED, 0.5), 1e-12)
        // rank 0.95 * 3 = 2.85 -> 3 + 0.85 * (4 - 3)
        assertEquals(3.85, errors.percentile95(Source.FUSED), 1e-12)
        assertEquals(4.0, errors.percentile(Source.FUSED, 1.0), 1e-12)
        // unsorted order is kept in errors()
        assertArrayEquals(doubleArrayOf(4.0, 1.0, 3.0, 2.0), errors.errors(Source.FUSED), 0.0)
    }

    @Test
    fun percentile_singleValue() {
        val errors = CheckpointErrors()
        errors.add(Source.WIFI, 2.0, 0.0, 0.0, 0.0)

        assertEquals(2.0, errors.percentile95(Source.WIFI), 0.0)
    }

    @Test
    fun add_growsStorage() {
        val errors = CheckpointErrors()
        for (i in 0 until 100) {
            errors.add(Source.WIFI, i.toDouble(), 0.0, 0.0, 0.0)
        }

        assertEquals(100, errors.count(Source.WIFI))
        assertEquals(99.0, errors.maximum(Source.WIFI), 0.0)
    }

    @Test
    fun clear_removesEverything() {
        val errors = CheckpointErrors()
        errors.add(Source.WIFI, 1.0, 0.0, 0.0, 0.0)
        errors.add(Source.FUSED, 1.0, 0.0, 0.0, 0.0)

        errors.clear()

        assertEquals(0, errors.count(Source.WIFI))
        assertEquals(0, errors.count(Source.FUSED))
    }

    @Test
    fun invalidArguments_throw() {
        val errors = CheckpointErrors()

        assertThrows(IllegalArgumentException::class.java) {
            errors.add(Source.WIFI, doubleArrayOf(1.0), doubleArrayOf(1.0, 2.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            errors.add(Source.WIFI, doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            errors.percentile(Source.WIFI, 1.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            errors.percentile(Source.WIFI, -0.1)
        }
    }
}
