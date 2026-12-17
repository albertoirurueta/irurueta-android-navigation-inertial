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
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.Executor

class RttRangingSourceTest {

    private val direct = Executor { it.run() }

    private val ids = listOf("a", "b", "c", "d", "e")

    /** Retries scheduled by the source, run by the tests. */
    private val retries = ArrayList<() -> Unit>()

    private val success = listOf(RttRawResult("a", true, 1000, 10, 1L))

    private fun source(backend: RttRangingBackend) =
        AndroidRttRangingSource(backend, ids, direct) { retries.add(it) }

    @Test
    fun start_requestsInChunksOfMaxPeers() {
        val backend = FakeRttBackend(2)
        val s = source(backend)
        s.start()
        assertEquals(listOf(listOf("a", "b")), backend.requests)
        backend.pending!!.onResults(success)
        assertEquals(listOf("c", "d"), backend.requests[1])
        backend.pending!!.onResults(success)
        assertEquals(listOf("e"), backend.requests[2])
        backend.pending!!.onResults(success)
        assertEquals(1L, s.roundCount)
        assertEquals(listOf("a", "b"), backend.requests[3])
    }

    @Test
    fun results_convertUnitsAndTimestamp() {
        val backend = FakeRttBackend(10)
        val s = source(backend)
        val got = ArrayList<RttRange>()
        s.listener = RttRangingSource.Listener { got.addAll(it) }
        s.start()
        backend.pending!!.onResults(listOf(RttRawResult("a", true, 1500, 20, 2000L)))
        assertEquals(1, got.size)
        assertEquals(RttRange("a", 1.5, 0.02, 2_000_000_000L), got[0])
        assertEquals(1L, s.rangeCount)
    }

    @Test
    fun failedResults_areDroppedAndCounted() {
        val backend = FakeRttBackend(10)
        val s = source(backend)
        val got = ArrayList<RttRange>()
        s.listener = RttRangingSource.Listener { got.addAll(it) }
        s.start()
        backend.pending!!.onResults(
            listOf(RttRawResult("a", false, 0, 0, 0L), RttRawResult("b", true, 1000, 10, 1L))
        )
        assertEquals(1, got.size)
        assertEquals("b", got[0].id)
        assertEquals(1L, s.failedCount)
    }

    @Test
    fun results_areDeliveredTogether() {
        val backend = FakeRttBackend(10)
        val s = source(backend)
        val sizes = ArrayList<Int>()
        s.listener = RttRangingSource.Listener { sizes.add(it.size) }
        s.start()
        backend.pending!!.onResults(
            listOf(RttRawResult("a", true, 1000, 10, 1L), RttRawResult("b", true, 1000, 10, 1L))
        )
        assertEquals(listOf(2), sizes)
    }

    @Test
    fun synchronousResultsWithoutValidRange_retryLaterInsteadOfRecursing() {
        var requests = 0
        val backend = object : RttRangingBackend by FakeRttBackend(10) {
            override fun startRanging(ids: List<String>, executor: Executor, callback: RttRangingBackend.Callback) {
                requests++
                callback.onResults(ids.map { RttRawResult(it, false, 0, 0, 0L) })
            }
        }
        val s = source(backend)
        s.start()
        assertEquals(1, requests)
        assertEquals(1, retries.size)
        retries[0]()
        assertEquals(2, requests)
        s.stop()
        retries[1]()
        assertEquals(2, requests)
    }

    @Test
    fun failure_isCountedAndRetriedLater() {
        val backend = FakeRttBackend(10)
        val s = source(backend)
        s.start()
        backend.pending!!.onFailure(1)
        assertEquals(1L, s.errorCount)
        assertEquals(1, backend.requests.size)
        retries.single()()
        assertEquals(2, backend.requests.size)
        // a request is in flight: neither an availability change nor a late retry makes another one
        backend.availabilityListener!!.invoke()
        retries.single()()
        assertEquals(2, backend.requests.size)
    }

    @Test
    fun unavailable_doesNotRequestUntilAvailable() {
        val backend = FakeRttBackend(10, false)
        val s = source(backend)
        s.start()
        assertTrue(backend.requests.isEmpty())
        backend.isAvailable = true
        backend.availabilityListener!!.invoke()
        assertEquals(1, backend.requests.size)
    }

    @Test
    fun stop_isIdempotentAndIgnoresLateResults() {
        val backend = FakeRttBackend(10)
        val s = source(backend)
        val got = ArrayList<RttRange>()
        s.listener = RttRangingSource.Listener { got.addAll(it) }
        s.stop()
        s.start()
        s.start()
        assertEquals(1, backend.requests.size)
        val late = backend.pending!!
        s.stop()
        s.stop()
        assertFalse(s.isStarted)
        assertNull(backend.availabilityListener)
        late.onResults(listOf(RttRawResult("a", true, 1000, 10, 1L)))
        late.onFailure(1)
        assertTrue(got.isEmpty())
        assertEquals(0L, s.errorCount)
    }

    @Test
    fun securityException_countsAsError() {
        val backend = object : RttRangingBackend by FakeRttBackend(10) {
            override fun startRanging(ids: List<String>, executor: Executor, callback: RttRangingBackend.Callback) {
                throw SecurityException()
            }
        }
        val s = source(backend)
        s.start()
        assertEquals(1L, s.errorCount)
    }

    @Test
    fun noAccessPoints_doesNothing() {
        val backend = FakeRttBackend(10)
        AndroidRttRangingSource(backend, emptyList(), direct) { retries.add(it) }.start()
        assertTrue(backend.requests.isEmpty())
    }

    @Test
    fun fakeSource_emitsOnlyWhileStarted() {
        val f = FakeRttRangingSource()
        val got = ArrayList<RttRange>()
        f.listener = RttRangingSource.Listener { got.addAll(it) }
        val r = RttRange("a", 1.0, 0.1, 1L)
        f.emit(r)
        f.start()
        f.emit(r)
        f.stop()
        assertEquals(listOf(r), got)
        assertEquals(1, f.startCount)
        assertEquals(1, f.stopCount)
    }
}
