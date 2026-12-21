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

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertTrue
import org.junit.Test

class ExternalHistoricStateTest {

    @Test
    fun constructor_setsDefaultValues() {
        val state = ExternalHistoricState()

        assertEquals(0L, state.timestampNs)
        assertArrayEquals(DoubleArray(3), state.position, 0.0)
        assertArrayEquals(DoubleArray(3), state.velocity, 0.0)
        assertEquals(1.0, state.attitude.a, 0.0)
        assertEquals(0.0, state.attitude.b, 0.0)
        assertEquals(0.0, state.attitude.c, 0.0)
        assertEquals(0.0, state.attitude.d, 0.0)
    }

    @Test
    fun copyFrom_copiesEveryValue() {
        val other = filledState()
        val state = ExternalHistoricState()

        state.copyFrom(other)

        assertEquals(TIMESTAMP_NS, state.timestampNs)
        assertArrayEquals(POSITION, state.position, 0.0)
        assertArrayEquals(VELOCITY, state.velocity, 0.0)
        assertEquals(0.5, state.attitude.a, 0.0)
        assertEquals(-0.5, state.attitude.b, 0.0)
        assertEquals(0.5, state.attitude.c, 0.0)
        assertEquals(-0.5, state.attitude.d, 0.0)
    }

    @Test
    fun copyFrom_copiesValuesNotReferences() {
        val other = filledState()
        val state = ExternalHistoricState()
        val position = state.position
        val velocity = state.velocity
        val attitude = state.attitude

        state.copyFrom(other)

        // the arrays of the snapshot are reused, not replaced by those of the source
        assertTrue(position === state.position)
        assertTrue(velocity === state.velocity)
        assertTrue(attitude === state.attitude)
        assertNotSame(other.position, state.position)

        // so a later change of the source is not seen
        other.position[0] = -1.0
        assertEquals(POSITION[0], state.position[0], 0.0)
    }

    /**
     * Creates a snapshot with every value different from its default.
     *
     * @return the snapshot.
     */
    private fun filledState(): ExternalHistoricState {
        val state = ExternalHistoricState()
        state.timestampNs = TIMESTAMP_NS
        POSITION.copyInto(state.position)
        VELOCITY.copyInto(state.velocity)
        state.attitude.a = 0.5
        state.attitude.b = -0.5
        state.attitude.c = 0.5
        state.attitude.d = -0.5
        return state
    }

    private companion object {
        /**
         * Timestamp of the filled snapshot, in nanoseconds.
         */
        const val TIMESTAMP_NS = 123_456_789L

        /**
         * NED position of the filled snapshot, in meters.
         */
        val POSITION = doubleArrayOf(1.0, -2.0, 3.0)

        /**
         * NED velocity of the filled snapshot, in m/s.
         */
        val VELOCITY = doubleArrayOf(0.1, 0.2, -0.3)
    }
}
