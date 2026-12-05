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
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

/**
 * Tests of [SampleRateMeter] with synthetic sensor timestamps at 50, 200 and 500 Hz.
 */
class SampleRateMeterTest {

    @Test
    fun constructor_withNonPositiveWindow_throws() {
        for (window in longArrayOf(0L, -1L, Long.MIN_VALUE)) {
            try {
                SampleRateMeter(window)
                fail("expected IllegalArgumentException")
            } catch (expected: IllegalArgumentException) {
                // expected
            }
        }
    }

    @Test
    fun defaultWindow_isOneSecond() {
        assertEquals(1_000_000_000L, SampleRateMeter.DEFAULT_WINDOW_NANOS)

        // 50 samples in the default window: not complete until the sample at one second
        val meter = SampleRateMeter()
        feed(meter, START_NANOS, 50, 50)
        assertTrue(meter.rateHz.isNaN())

        meter.onSample(START_NANOS + NANOS_PER_SECOND)
        assertEquals(50.0, meter.rateHz, 0.0)
    }

    @Test
    fun rateHz_beforeFirstWindow_isNaN() {
        val meter = SampleRateMeter()
        assertTrue(meter.rateHz.isNaN())

        meter.onSample(START_NANOS)
        assertTrue(meter.rateHz.isNaN())

        meter.onSample(START_NANOS + NANOS_PER_SECOND - 1L)
        assertTrue(meter.rateHz.isNaN())
    }

    @Test
    fun rateHz_at50Hz_is50() {
        assertSteadyRate(50)
    }

    @Test
    fun rateHz_at200Hz_is200() {
        assertSteadyRate(200)
    }

    @Test
    fun rateHz_at500Hz_is500() {
        assertSteadyRate(500)
    }

    @Test
    fun rateHz_withShorterWindow_scalesCountByWindowLength() {
        // 200 Hz in windows of 100 ms: 20 samples per window
        val meter = SampleRateMeter(100_000_000L)
        feed(meter, START_NANOS, 200, 20)
        assertTrue(meter.rateHz.isNaN())

        feed(meter, START_NANOS + 100_000_000L, 200, 1)
        assertEquals(200.0, meter.rateHz, 1e-9)
    }

    @Test
    fun rateHz_withPeriodNotDividingWindow_isWithinOneSamplePerWindow() {
        // 30 ms period (33.3 Hz): 33 or 34 samples fall in each window of one second
        val meter = SampleRateMeter()
        val periodNanos = 30_000_000L
        var windows = 0
        var previous = Double.NaN
        for (i in 0L until 400L) {
            meter.onSample(START_NANOS + i * periodNanos)
            val rate = meter.rateHz
            if (!rate.isNaN()) {
                assertTrue("rate $rate", rate == 33.0 || rate == 34.0)
                if (rate != previous) {
                    windows++
                    previous = rate
                }
            }
        }

        // both counts are seen: windows stay aligned to the first sample instead of restarting at
        // the sample that closes them
        assertTrue(windows >= 2)
    }

    @Test
    fun rateHz_whenRateChangesBetweenWindows_followsOneWindowLater() {
        val meter = SampleRateMeter()

        // first window at 50 Hz
        feed(meter, START_NANOS, 50, 50)
        assertTrue(meter.rateHz.isNaN())

        // second window at 200 Hz: its first sample closes the first window
        feed(meter, START_NANOS + NANOS_PER_SECOND, 200, 1)
        assertEquals(50.0, meter.rateHz, 0.0)
        feed(meter, START_NANOS + NANOS_PER_SECOND + 5_000_000L, 200, 199)
        assertEquals(50.0, meter.rateHz, 0.0)

        // third window at 500 Hz
        feed(meter, START_NANOS + 2L * NANOS_PER_SECOND, 500, 500)
        assertEquals(200.0, meter.rateHz, 0.0)

        // fourth window back at 50 Hz
        feed(meter, START_NANOS + 3L * NANOS_PER_SECOND, 50, 50)
        assertEquals(500.0, meter.rateHz, 0.0)

        meter.onSample(START_NANOS + 4L * NANOS_PER_SECOND)
        assertEquals(50.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_withTimestampGoingBackwards_isIgnored() {
        val meter = SampleRateMeter()

        // 50 Hz with an out-of-order duplicate of an old sample after every sample
        val periodNanos = NANOS_PER_SECOND / 50
        for (i in 0L until 50L) {
            val timestamp = START_NANOS + i * periodNanos
            meter.onSample(timestamp)
            meter.onSample(timestamp - 1L)
            meter.onSample(timestamp - 3L * NANOS_PER_SECOND)
        }
        assertTrue(meter.rateHz.isNaN())

        meter.onSample(START_NANOS + NANOS_PER_SECOND)

        assertEquals(50.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_earlierThanFirstSample_doesNotMoveTheWindow() {
        val meter = SampleRateMeter()

        meter.onSample(START_NANOS)
        // would open the window half a second earlier if it were accepted
        meter.onSample(START_NANOS - NANOS_PER_SECOND / 2)
        meter.onSample(START_NANOS + NANOS_PER_SECOND - 1L)
        assertTrue(meter.rateHz.isNaN())

        meter.onSample(START_NANOS + NANOS_PER_SECOND)
        assertEquals(2.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_withRepeatedTimestamp_isCounted() {
        val meter = SampleRateMeter()

        meter.onSample(START_NANOS)
        meter.onSample(START_NANOS)
        meter.onSample(START_NANOS + 1L)
        meter.onSample(START_NANOS + NANOS_PER_SECOND)

        assertEquals(3.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_afterGapOfSeveralWindows_reportsZeroAndRestartsWindow() {
        val meter = SampleRateMeter()
        feed(meter, START_NANOS, 50, 51)
        assertEquals(50.0, meter.rateHz, 0.0)

        // nothing for 5.5 s: the last complete window is empty
        val resumeNanos = START_NANOS + 6L * NANOS_PER_SECOND + NANOS_PER_SECOND / 2
        meter.onSample(resumeNanos)
        assertEquals(0.0, meter.rateHz, 0.0)

        // the new window starts at the sample that ended the gap
        feed(meter, resumeNanos + 5_000_000L, 200, 199)
        assertEquals(0.0, meter.rateHz, 0.0)
        meter.onSample(resumeNanos + NANOS_PER_SECOND)
        assertEquals(200.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_exactlyTwoWindowsLater_reportsZero() {
        val meter = SampleRateMeter()

        meter.onSample(START_NANOS)
        meter.onSample(START_NANOS + 2L * NANOS_PER_SECOND)

        assertEquals(0.0, meter.rateHz, 0.0)
    }

    @Test
    fun onSample_justBeforeTwoWindowsLater_reportsCountOfClosedWindow() {
        val meter = SampleRateMeter()

        meter.onSample(START_NANOS)
        meter.onSample(START_NANOS + 2L * NANOS_PER_SECOND - 1L)

        assertEquals(1.0, meter.rateHz, 0.0)
    }

    @Test
    fun reset_clearsRateAndStartsNewFirstWindow() {
        val meter = SampleRateMeter()
        feed(meter, START_NANOS, 200, 250)
        assertEquals(200.0, meter.rateHz, 0.0)

        meter.reset()
        assertTrue(meter.rateHz.isNaN())

        // the clock may restart from an earlier time, and the 50 samples left in the discarded
        // window are not counted
        feed(meter, 0L, 500, 500)
        assertTrue(meter.rateHz.isNaN())
        meter.onSample(NANOS_PER_SECOND)
        assertEquals(500.0, meter.rateHz, 0.0)
    }

    @Test
    fun reset_beforeAnySample_keepsRateNaN() {
        val meter = SampleRateMeter()

        meter.reset()

        assertTrue(meter.rateHz.isNaN())
    }

    /**
     * Checks that a steady stream gives exactly its rate in every window of one second.
     *
     * @param rateHz sample rate; its period must be a whole number of nanoseconds.
     */
    private fun assertSteadyRate(rateHz: Int) {
        val meter = SampleRateMeter()
        val periodNanos = NANOS_PER_SECOND / rateHz

        // first window: no rate yet
        feed(meter, START_NANOS, rateHz, rateHz)
        assertTrue(meter.rateHz.isNaN())

        // five more seconds: the rate is known from the first sample of the second window on
        for (i in rateHz until 6 * rateHz) {
            meter.onSample(START_NANOS + i * periodNanos)
            assertEquals(rateHz.toDouble(), meter.rateHz, 0.0)
        }
    }

    /**
     * Feeds evenly spaced samples.
     *
     * @param meter meter under test.
     * @param startNanos timestamp of the first sample.
     * @param rateHz sample rate; its period must be a whole number of nanoseconds.
     * @param samples number of samples to feed.
     */
    private fun feed(meter: SampleRateMeter, startNanos: Long, rateHz: Int, samples: Int) {
        val periodNanos = NANOS_PER_SECOND / rateHz
        for (i in 0 until samples) {
            meter.onSample(startNanos + i * periodNanos)
        }
    }

    private companion object {
        const val NANOS_PER_SECOND = 1_000_000_000L

        /** Arbitrary origin of the synthetic sensor clock (time since boot). */
        const val START_NANOS = 123_456_789_012L
    }
}
