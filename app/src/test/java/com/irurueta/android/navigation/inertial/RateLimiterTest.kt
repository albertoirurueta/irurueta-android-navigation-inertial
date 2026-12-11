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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

/**
 * Tests of [RateLimiter] with synthetic sensor timestamps at 50, 200 and 500 Hz.
 */
class RateLimiterTest {

    @Test
    fun constructor_withNegativeInterval_throws() {
        try {
            RateLimiter(-1L)
            fail("expected IllegalArgumentException")
        } catch (expected: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun textInterval_isTenHertz() {
        assertEquals(100_000_000L, RateLimiter.TEXT_INTERVAL_NANOS)
    }

    @Test
    fun tryAcquire_firstCall_isGrantedWhateverTheTimestamp() {
        for (timestamp in longArrayOf(0L, 1L, -5L, START_NANOS, Long.MAX_VALUE, Long.MIN_VALUE)) {
            val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

            assertTrue(limiter.tryAcquire(timestamp))
        }
    }

    @Test
    fun tryAcquire_beforeInterval_isRefusedAndAtIntervalIsGranted() {
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        assertTrue(limiter.tryAcquire(START_NANOS))
        assertFalse(limiter.tryAcquire(START_NANOS))
        assertFalse(limiter.tryAcquire(START_NANOS + 1L))
        assertFalse(limiter.tryAcquire(START_NANOS + RateLimiter.TEXT_INTERVAL_NANOS - 1L))
        assertTrue(limiter.tryAcquire(START_NANOS + RateLimiter.TEXT_INTERVAL_NANOS))
        assertFalse(limiter.tryAcquire(START_NANOS + RateLimiter.TEXT_INTERVAL_NANOS + 1L))
    }

    @Test
    fun tryAcquire_refusedCalls_doNotMoveTheReference() {
        val limiter = RateLimiter(100L)

        assertTrue(limiter.tryAcquire(0L))
        assertFalse(limiter.tryAcquire(60L))
        // 100 after the granted call, only 40 after the refused one
        assertTrue(limiter.tryAcquire(100L))
        // the interval is measured from the last granted call, not on a fixed grid
        assertFalse(limiter.tryAcquire(150L))
        assertTrue(limiter.tryAcquire(250L))
        assertFalse(limiter.tryAcquire(300L))
        assertTrue(limiter.tryAcquire(350L))
    }

    @Test
    fun tryAcquire_at50Hz_grantsTenPerSecond() {
        assertEquals(10, countGranted(50, 1.0))
        assertEquals(100, countGranted(50, 10.0))
    }

    @Test
    fun tryAcquire_at200Hz_grantsTenPerSecond() {
        assertEquals(10, countGranted(200, 1.0))
        assertEquals(100, countGranted(200, 10.0))
    }

    @Test
    fun tryAcquire_at500Hz_grantsTenPerSecond() {
        assertEquals(10, countGranted(500, 1.0))
        assertEquals(100, countGranted(500, 10.0))
    }

    @Test
    fun tryAcquire_withPeriodNotDividingInterval_grantsEveryFirstSampleAtOrAfterInterval() {
        // 30 ms period: samples at 0, 30, 60, 90, 120... ms; granted at 0, 120, 240... ms
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)
        val periodNanos = 30_000_000L
        val granted = ArrayList<Long>()
        for (i in 0L until 13L) {
            if (limiter.tryAcquire(i * periodNanos)) {
                granted.add(i)
            }
        }

        assertEquals(listOf(0L, 4L, 8L, 12L), granted)
    }

    @Test
    fun tryAcquire_withTimestampGoingBackwards_isRefusedAndIgnored() {
        val limiter = RateLimiter(100L)

        assertTrue(limiter.tryAcquire(1_000L))
        // earlier than the granted call, even by more than one interval
        assertFalse(limiter.tryAcquire(999L))
        assertFalse(limiter.tryAcquire(500L))
        assertFalse(limiter.tryAcquire(-1_000L))
        // the reference is still 1000
        assertFalse(limiter.tryAcquire(1_099L))
        assertTrue(limiter.tryAcquire(1_100L))
    }

    @Test
    fun tryAcquire_withZeroInterval_grantsEveryCallNotGoingBackwards() {
        val limiter = RateLimiter(0L)

        assertTrue(limiter.tryAcquire(10L))
        assertTrue(limiter.tryAcquire(10L))
        assertTrue(limiter.tryAcquire(11L))
        assertFalse(limiter.tryAcquire(9L))
        assertTrue(limiter.tryAcquire(11L))
    }

    @Test
    fun reset_grantsNextCall() {
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        assertTrue(limiter.tryAcquire(START_NANOS))
        assertFalse(limiter.tryAcquire(START_NANOS + 1L))

        limiter.reset()

        assertTrue(limiter.tryAcquire(START_NANOS + 2L))
        assertFalse(limiter.tryAcquire(START_NANOS + 3L))
    }

    @Test
    fun reset_allowsClockRestartingFromAnEarlierTime() {
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        assertTrue(limiter.tryAcquire(START_NANOS))
        assertFalse(limiter.tryAcquire(0L))

        limiter.reset()

        assertTrue(limiter.tryAcquire(0L))
        assertFalse(limiter.tryAcquire(RateLimiter.TEXT_INTERVAL_NANOS - 1L))
        assertTrue(limiter.tryAcquire(RateLimiter.TEXT_INTERVAL_NANOS))
    }

    @Test
    fun reset_beforeAnyCall_keepsFirstCallGranted() {
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

        limiter.reset()

        assertTrue(limiter.tryAcquire(START_NANOS))
    }

    /**
     * Feeds a text limiter with evenly spaced samples and counts the granted calls.
     *
     * @param rateHz sample rate; its period must be a whole number of nanoseconds.
     * @param seconds duration of the stream; the sample at exactly this time is not included.
     * @return number of calls granted.
     */
    private fun countGranted(rateHz: Int, seconds: Double): Int {
        val limiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)
        val periodNanos = NANOS_PER_SECOND / rateHz
        val samples = (seconds * rateHz).toInt()
        var granted = 0
        for (i in 0 until samples) {
            if (limiter.tryAcquire(START_NANOS + i * periodNanos)) {
                granted++
            }
        }
        return granted
    }

    private companion object {
        const val NANOS_PER_SECOND = 1_000_000_000L

        /** Arbitrary origin of the synthetic sensor clock (time since boot). */
        const val START_NANOS = 123_456_789_012L
    }
}
