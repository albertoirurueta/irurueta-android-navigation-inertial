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
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Test

class MapAlignmentTest {

    @Test
    fun constructor_isIdentity() {
        val alignment = MapAlignment()
        assertEquals(0.0, alignment.x, 0.0)
        assertEquals(0.0, alignment.y, 0.0)
        assertEquals(0.0, alignment.height, 0.0)
        assertEquals(0.0, alignment.yawRad, 0.0)
    }

    @Test
    fun set_storesValues() {
        val alignment = MapAlignment()
        assertSame(alignment, alignment.set(1.0, 2.0, 3.0, 4.0))
        assertEquals(1.0, alignment.x, 0.0)
        assertEquals(2.0, alignment.y, 0.0)
        assertEquals(3.0, alignment.height, 0.0)
        assertEquals(4.0, alignment.yawRad, 0.0)
    }

    @Test
    fun set_nonFinite_throwsAndKeepsValues() {
        val alignment = MapAlignment().set(1.0, 2.0, 3.0, 4.0)
        assertThrows(IllegalArgumentException::class.java) { alignment.set(Double.NaN, 0.0, 0.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { alignment.set(0.0, Double.NaN, 0.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { alignment.set(0.0, 0.0, Double.NaN, 0.0) }
        assertThrows(IllegalArgumentException::class.java) {
            alignment.set(0.0, 0.0, 0.0, Double.POSITIVE_INFINITY)
        }
        assertEquals(1.0, alignment.x, 0.0)
    }

    @Test
    fun copyFrom_copiesValues() {
        val source = MapAlignment().set(1.0, 2.0, 3.0, 4.0)
        val target = MapAlignment()
        assertSame(target, target.copyFrom(source))
        assertEquals(1.0, target.x, 0.0)
        assertEquals(2.0, target.y, 0.0)
        assertEquals(3.0, target.height, 0.0)
        assertEquals(4.0, target.yawRad, 0.0)
    }

    @Test
    fun identity_resets() {
        val alignment = MapAlignment().set(1.0, 2.0, 3.0, 4.0)
        assertSame(alignment, alignment.identity())
        assertEquals(0.0, alignment.x, 0.0)
        assertEquals(0.0, alignment.y, 0.0)
        assertEquals(0.0, alignment.height, 0.0)
        assertEquals(0.0, alignment.yawRad, 0.0)
    }
}
