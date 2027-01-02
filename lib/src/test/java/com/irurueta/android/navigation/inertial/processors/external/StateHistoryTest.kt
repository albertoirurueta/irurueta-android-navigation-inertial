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

import com.irurueta.geometry.Quaternion
import kotlin.math.PI
import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

class StateHistoryTest {

    @Test
    fun constructor_computesCapacityAndStartsEmpty() {
        val history = StateHistory(1_000 * MS, 10 * MS)

        assertEquals(102, history.capacity)
        assertEquals(0, history.size)
        assertEquals(Long.MAX_VALUE, history.oldestTimestampNs)
        assertEquals(StateHistory.Status.EMPTY, history.interpolate(0L, ExternalHistoricState()))
    }

    @Test
    fun constructor_whenInvalid_throws() {
        assertThrows(IllegalArgumentException::class.java) { StateHistory(0L, MS) }
        assertThrows(IllegalArgumentException::class.java) { StateHistory(MS, 0L) }
    }

    @Test
    fun interpolate_whenWrongAttitudeSize_throws() {
        val history = StateHistory(10 * MS, MS)
        assertThrows(IllegalArgumentException::class.java) {
            history.interpolate(0L, ExternalHistoricState(), DoubleArray(3))
        }
    }

    @Test
    fun record_wrapsAroundOverwritingOldest() {
        val history = StateHistory(10 * MS, MS)
        val capacity = history.capacity
        val total = capacity * 3 + 5
        for (i in 0 until total) {
            recordIdentity(history, i * MS, i.toDouble())
        }

        assertEquals(capacity, history.size)
        val oldestIndex = total - capacity
        assertEquals(oldestIndex * MS, history.oldestTimestampNs)
        assertEquals((total - 1) * MS, history.newestTimestampNs)
        val result = ExternalHistoricState()
        for (i in oldestIndex until total) {
            assertEquals(StateHistory.Status.OK, history.interpolate(i * MS, result))
            assertEquals(i.toDouble(), result.position[0], 0.0)
            assertEquals(2.0 * i, result.velocity[1], 0.0)
        }
        assertEquals(
            StateHistory.Status.TOO_OLD,
            history.interpolate((oldestIndex - 1) * MS, result)
        )
    }

    @Test
    fun record_decimatesByMinInterval() {
        val history = StateHistory(100 * MS, 10 * MS)

        assertTrue(recordIdentity(history, 0L, 0.0))
        assertFalse(recordIdentity(history, 5 * MS, 1.0))
        assertFalse(recordIdentity(history, 9 * MS, 2.0))
        assertTrue(recordIdentity(history, 10 * MS, 3.0))
        assertFalse(recordIdentity(history, 15 * MS, 4.0))
        assertTrue(recordIdentity(history, 20 * MS, 5.0))

        assertEquals(3, history.size)
        val result = ExternalHistoricState()
        assertEquals(StateHistory.Status.OK, history.interpolate(10 * MS, result))
        assertEquals(3.0, result.position[0], 0.0)
    }

    @Test
    fun record_decimatedSample_isTheProvisionalNewestEntryUntilTheNextOne() {
        val history = StateHistory(100 * MS, 10 * MS)
        val result = ExternalHistoricState()

        assertTrue(recordIdentity(history, 0L, 0.0))
        assertFalse(recordIdentity(history, 5 * MS, 1.0))
        // the history reaches the last sample although it was decimated
        assertEquals(2, history.size)
        assertEquals(5 * MS, history.newestTimestampNs)
        assertEquals(StateHistory.Status.OK, history.interpolate(5 * MS, result))
        assertEquals(1.0, result.position[0], 0.0)
        assertEquals(StateHistory.Status.OK, history.interpolate(4 * MS, result))
        assertEquals(0.8, result.position[0], 1e-12)

        // the next decimated sample takes its place
        assertFalse(recordIdentity(history, 9 * MS, 2.0))
        assertEquals(2, history.size)
        assertEquals(9 * MS, history.newestTimestampNs)

        // and so does the next kept one
        assertTrue(recordIdentity(history, 10 * MS, 3.0))
        assertEquals(2, history.size)
        assertEquals(StateHistory.Status.OK, history.interpolate(5 * MS, result))
        assertEquals(1.5, result.position[0], 1e-12)

        // a timestamp that does not advance is ignored
        assertFalse(recordIdentity(history, 10 * MS, 9.0))
        assertEquals(2, history.size)

        history.clear()
        assertTrue(recordIdentity(history, 3 * MS, 0.0))
        assertEquals(1, history.size)
    }

    @Test
    fun interpolate_fillsTheAttitudeOfTheResult() {
        val history = StateHistory(100 * MS, 10 * MS)
        val half = sqrt(0.5)
        // identity, then a quarter turn about the down axis: (a, b, c, d) with a the scalar part
        history.record(0L, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        history.record(10 * MS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, half, 0.0, 0.0, half)
        val result = ExternalHistoricState()
        val array = DoubleArray(4)

        assertEquals(StateHistory.Status.OK, history.interpolate(5 * MS, result, array))

        // an eighth of a turn
        assertEquals(cos(PI / 8.0), result.attitude.a, 1e-12)
        assertEquals(0.0, result.attitude.b, 1e-12)
        assertEquals(0.0, result.attitude.c, 1e-12)
        assertEquals(sin(PI / 8.0), result.attitude.d, 1e-12)
        assertEquals(result.attitude.a, array[0], 0.0)
        assertEquals(result.attitude.d, array[3], 0.0)

        val copy = ExternalHistoricState()
        copy.copyFrom(result)
        assertEquals(result.attitude.a, copy.attitude.a, 0.0)
        assertEquals(result.attitude.d, copy.attitude.d, 0.0)
    }

    @Test
    fun interpolate_boundaries() {
        val history = StateHistory(100 * MS, 10 * MS)
        val result = ExternalHistoricState()
        assertEquals(StateHistory.Status.EMPTY, history.interpolate(0L, result))

        recordIdentity(history, 100 * MS, 1.0)
        recordIdentity(history, 110 * MS, 2.0)

        assertEquals(StateHistory.Status.TOO_OLD, history.interpolate(100 * MS - 1, result))
        assertEquals(StateHistory.Status.IN_FUTURE, history.interpolate(110 * MS + 1, result))
        assertEquals(StateHistory.Status.OK, history.interpolate(100 * MS, result))
        assertEquals(1.0, result.position[0], 0.0)
        assertEquals(StateHistory.Status.OK, history.interpolate(110 * MS, result))
        assertEquals(2.0, result.position[0], 0.0)
        assertEquals(StateHistory.Status.OK, history.interpolate(105 * MS, result))
        assertEquals(1.5, result.position[0], 1e-12)

        history.clear()
        assertEquals(0, history.size)
        assertEquals(StateHistory.Status.EMPTY, history.interpolate(100 * MS, result))
        assertTrue(recordIdentity(history, 0L, 0.0))
    }

    @Test
    fun interpolate_constantAcceleration_errorBoundedByStep() {
        val a = 4.0 // walking acceleration, m/s^2
        val h = 2 * MS
        val history = StateHistory(1_000 * MS, h)
        val steps = 1_000
        for (i in 0 until steps) {
            val t = i * h * 1e-9
            history.record(
                i * h, 0.5 * a * t * t, 0.0, 0.0, a * t, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0
            )
        }

        val bound = a * (h * 1e-9) * (h * 1e-9) / 8.0
        val result = ExternalHistoricState()
        var maxError = 0.0
        val first = history.oldestTimestampNs
        var ts = first
        while (ts <= history.newestTimestampNs) {
            assertEquals(StateHistory.Status.OK, history.interpolate(ts, result))
            val t = ts * 1e-9
            val exactPosition = 0.5 * a * t * t
            maxError = maxOf(maxError, abs(result.position[0] - exactPosition))
            assertEquals(a * t, result.velocity[0], 1e-9)
            ts += 313_000L // not a multiple of the spacing
        }
        assertTrue("max error $maxError", maxError <= bound * (1.0 + 1e-6) + 1e-12)
        assertTrue(maxError > 0.0)
    }

    @Test
    fun interpolate_attitude_isExactAtSamplesAndNlerpBetween() {
        for (degrees in doubleArrayOf(0.0, 90.0, 179.0)) {
            val history = StateHistory(100 * MS, 10 * MS)
            val theta = Math.toRadians(degrees)
            history.record(0L, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
            history.record(
                10 * MS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, sin(theta / 2.0), cos(theta / 2.0)
            )
            val result = ExternalHistoricState()
            val q = DoubleArray(4)

            assertEquals(StateHistory.Status.OK, history.interpolate(0L, result, q))
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0, 1.0), q)
            assertEquals(StateHistory.Status.OK, history.interpolate(10 * MS, result, q))
            assertEquals(sin(theta / 2.0), q[2], 1e-12)
            assertEquals(cos(theta / 2.0), q[3], 1e-12)

            // nlerp of symmetric quaternions gives exactly the middle angle
            assertEquals(StateHistory.Status.OK, history.interpolate(5 * MS, result, q))
            assertEquals(sin(theta / 4.0), q[2], 1e-12)
            assertEquals(cos(theta / 4.0), q[3], 1e-12)
            assertEquals(1.0, q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1e-12)
        }
    }

    @Test
    fun interpolate_attitude_usesShortestArc() {
        val history = StateHistory(100 * MS, 10 * MS)
        val theta = Math.toRadians(90.0)
        history.record(0L, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        // same rotation as 90 degrees but with the opposite sign
        history.record(
            10 * MS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, -sin(theta / 2.0), -cos(theta / 2.0)
        )
        val q = DoubleArray(4)

        history.interpolate(5 * MS, ExternalHistoricState(), q)

        assertEquals(sin(theta / 4.0), q[2], 1e-12)
        assertEquals(cos(theta / 4.0), q[3], 1e-12)
    }

    @Test
    fun recordAndInterpolate_doNotAllocate() {
        val history = StateHistory(100 * MS, MS)
        val result = ExternalHistoricState()
        val q = DoubleArray(4)
        val iterations = 5_000
        var offset = 0

        fun run() {
            for (i in 0 until iterations) {
                val t = (offset + i) * MS
                history.record(t, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 1.0)
                history.interpolate(t - MS / 2, result, q)
                history.interpolate(t, result)
            }
            offset += iterations
        }

        // The interpolation writes the attitude through the four setters of the irurueta
        // Quaternion. Those setters allocate nothing, but other tests of this module record calls
        // that return a Quaternion on MockK spies, which makes MockK instrument the Quaternion
        // class for the rest of the virtual machine: from then on every call to one of its
        // methods allocates inside the mocking agent. So the reference is what the same number of
        // setter calls allocates here (zero in a virtual machine without that instrumentation),
        // and the history must not allocate anything on top of it.
        val quaternion = Quaternion()

        fun setters() {
            // two interpolations per iteration
            for (i in 0 until 2 * iterations) {
                quaternion.a = 1.0
                quaternion.b = 0.0
                quaternion.c = 0.0
                quaternion.d = 0.0
            }
        }

        run()
        run()
        setters()
        setters()

        val reference = minAllocatedBytes { setters() }
        assertEquals(reference, minAllocatedBytes { run() })
    }

    @Test
    fun shift_addsTheCorrectionToEveryStoredPositionAndVelocity() {
        // capacity 4: the ring wraps, so the shift must follow the logical order
        val history = StateHistory(20L, 10L)
        for (i in 0 until 6) {
            history.record(i * 10L, i.toDouble(), 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        }
        val state = ExternalHistoricState()

        history.shift(0.5, -1.0, 2.0, 0.1, 0.2, -0.3)

        assertEquals(StateHistory.Status.OK, history.interpolate(35L, state))
        assertEquals(3.5 + 0.5, state.position[0], 1e-12)
        assertEquals(-1.0, state.position[1], 1e-12)
        assertEquals(2.0, state.position[2], 1e-12)
        assertEquals(1.1, state.velocity[0], 1e-12)
        assertEquals(0.2, state.velocity[1], 1e-12)
        assertEquals(-0.3, state.velocity[2], 1e-12)
        assertEquals(StateHistory.Status.OK, history.interpolate(history.newestTimestampNs, state))
        assertEquals(5.5, state.position[0], 1e-12)
    }

    @Test
    fun transform_whenRingHasWrapped_rotatesAndTranslatesEveryStoredState() {
        // capacity 4 and six samples: the head is not at the start of the ring
        val history = StateHistory(20L, 10L)
        for (i in 0 until 6) {
            history.record(
                i * 10L, i.toDouble(), 2.0, 3.0, 4.0, 5.0 + i, 6.0, 0.5, 0.5, 0.5, 0.5
            )
        }
        val q = DoubleArray(4)
        val state = ExternalHistoricState()

        history.transform(ROTATION, TRANSLATION)

        assertEquals(4, history.size)
        assertEquals(20L, history.oldestTimestampNs)
        assertEquals(50L, history.newestTimestampNs)
        for (i in 2 until 6) {
            assertEquals(StateHistory.Status.OK, history.interpolate(i * 10L, state, q))
            assertTransformed(doubleArrayOf(i.toDouble(), 2.0, 3.0), TRANSLATION, state.position)
            assertTransformed(doubleArrayOf(4.0, 5.0 + i, 6.0), DoubleArray(3), state.velocity)
            // attitudes are not changed
            assertArrayEquals(doubleArrayOf(0.5, 0.5, 0.5, 0.5), q)
        }
        // interpolating between the transformed states is transforming the interpolated one
        assertEquals(StateHistory.Status.OK, history.interpolate(35L, state))
        assertTransformed(doubleArrayOf(3.5, 2.0, 3.0), TRANSLATION, state.position)
        assertTransformed(doubleArrayOf(4.0, 8.5, 6.0), DoubleArray(3), state.velocity)
    }

    @Test
    fun transform_whenNewestEntryIsProvisional_transformsItAndKeepsTheDecimation() {
        val history = StateHistory(100 * MS, 10 * MS)
        val state = ExternalHistoricState()
        assertTrue(recordIdentity(history, 0L, 1.0))
        assertFalse(recordIdentity(history, 5 * MS, 2.0))

        history.transform(ROTATION, TRANSLATION)

        assertEquals(2, history.size)
        assertEquals(StateHistory.Status.OK, history.interpolate(5 * MS, state))
        assertTransformed(doubleArrayOf(2.0, 0.0, 0.0), TRANSLATION, state.position)
        assertTransformed(doubleArrayOf(0.0, 4.0, 0.0), DoubleArray(3), state.velocity)

        // the next sample, already in the new frame, still replaces the provisional entry
        assertTrue(recordIdentity(history, 10 * MS, 7.0))
        assertEquals(2, history.size)
        assertEquals(StateHistory.Status.OK, history.interpolate(10 * MS, state))
        assertEquals(7.0, state.position[0], 0.0)
        assertEquals(StateHistory.Status.OK, history.interpolate(0L, state))
        assertTransformed(doubleArrayOf(1.0, 0.0, 0.0), TRANSLATION, state.position)
    }

    @Test
    fun transform_whenEmpty_doesNothing() {
        val history = StateHistory(10 * MS, MS)

        history.transform(ROTATION, TRANSLATION)

        assertEquals(0, history.size)
        assertEquals(StateHistory.Status.EMPTY, history.interpolate(0L, ExternalHistoricState()))
    }

    @Test
    fun transform_whenWrongSizes_throws() {
        val history = StateHistory(10 * MS, MS)
        assertThrows(IllegalArgumentException::class.java) {
            history.transform(DoubleArray(8), TRANSLATION)
        }
        assertThrows(IllegalArgumentException::class.java) {
            history.transform(ROTATION, DoubleArray(4))
        }
    }

    @Test
    fun transform_doesNotAllocate() {
        val history = StateHistory(100 * MS, MS)
        for (i in 0 until history.capacity) {
            recordIdentity(history, i * MS, 1.0)
        }

        fun run() {
            for (i in 0 until 1_000) {
                history.transform(ROTATION, TRANSLATION)
            }
        }

        run()
        run()

        assertEquals(0L, minAllocatedBytes { run() })
    }

    /** Asserts the stored states are those recorded, after the transform. */
    private fun assertTransformed(
        vector: DoubleArray,
        translation: DoubleArray,
        actual: DoubleArray
    ) {
        for (row in 0 until 3) {
            var expected = translation[row]
            for (column in 0 until 3) {
                expected += ROTATION[row * 3 + column] * vector[column]
            }
            assertEquals(expected, actual[row], 1e-12)
        }
    }

    private fun recordIdentity(history: StateHistory, timestampNs: Long, value: Double) =
        history.record(
            timestampNs, value, 0.0, 0.0, 0.0, 2.0 * value, 0.0, 0.0, 0.0, 0.0, 1.0
        )

    private fun assertArrayEquals(expected: DoubleArray, actual: DoubleArray) {
        org.junit.Assert.assertArrayEquals(expected, actual, 1e-12)
    }

    private companion object {
        const val MS = 1_000_000L

        /** Tilt of 0.2 rad about north followed by 0.1 rad about east, row-major. */
        val ROTATION = doubleArrayOf(
            cos(0.1), sin(0.1) * sin(0.2), sin(0.1) * cos(0.2),
            0.0, cos(0.2), -sin(0.2),
            -sin(0.1), cos(0.1) * sin(0.2), cos(0.1) * cos(0.2)
        )

        val TRANSLATION = doubleArrayOf(-1_000.0, 250.0, 0.08)
    }
}
