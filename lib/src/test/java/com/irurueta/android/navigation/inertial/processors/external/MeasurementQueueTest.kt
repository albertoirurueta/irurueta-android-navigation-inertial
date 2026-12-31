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
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.atomic.AtomicBoolean

class MeasurementQueueTest {

    @Test
    fun constructor_invalidCapacity_throws() {
        assertThrows(IllegalArgumentException::class.java) { MeasurementQueue(0) }
        assertThrows(IllegalArgumentException::class.java) { MeasurementQueue(-1) }
    }

    @Test
    fun defaults_areEmpty() {
        val queue = MeasurementQueue(3)
        assertEquals(3, queue.capacity)
        assertEquals(0, queue.size)
        assertEquals(0L, queue.droppedCount)
        assertFalse(queue.pollUpTo(Long.MAX_VALUE, MeasurementQueue.Slot()))
    }

    @Test
    fun poll_ordersByTimestampAndKeepsKind() {
        val queue = MeasurementQueue(5)
        assertTrue(queue.submit(fix(30, 3)))
        assertTrue(queue.submit(range(10, 1)))
        assertTrue(queue.submit(fix(20, 2)))
        assertEquals(3, queue.size)

        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(ExternalMeasurementKind.RANGE, slot.kind)
        assertEquals(10L, slot.measurement.timestampNs)
        assertEquals(1, slot.range.sourceId)
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(ExternalMeasurementKind.POSITION_FIX, slot.kind)
        assertEquals(20L, slot.positionFix.timestampNs)
        assertEquals(2.0, slot.positionFix.x, 0.0)
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(30L, slot.measurement.timestampNs)
        assertFalse(queue.pollUpTo(100, slot))
        assertEquals(0, queue.size)
    }

    @Test
    fun poll_ties_keepArrivalOrder() {
        val queue = MeasurementQueue(5)
        queue.submit(fix(10, 1))
        queue.submit(range(10, 2))
        queue.submit(fix(5, 3))
        queue.submit(fix(10, 4))

        val slot = MeasurementQueue.Slot()
        val ids = ArrayList<Int>()
        while (queue.pollUpTo(10, slot)) {
            ids.add(slot.measurement.sourceId)
        }
        assertEquals(listOf(3, 1, 2, 4), ids)
    }

    @Test
    fun submit_whenFull_dropsOldestAndCounts() {
        val queue = MeasurementQueue(2)
        assertTrue(queue.submit(fix(10, 1)))
        assertTrue(queue.submit(fix(20, 2)))
        assertEquals(0L, queue.droppedCount)
        assertTrue(queue.submit(fix(30, 3)))
        assertEquals(1L, queue.droppedCount)
        assertEquals(2, queue.size)
        // older than everything stored: the new one is dropped, not a newer one
        assertFalse(queue.submit(fix(15, 4)))
        assertEquals(2L, queue.droppedCount)
        assertEquals(2, queue.size)
        // not older than the oldest stored one (a tie): the stored one is dropped
        assertTrue(queue.submit(fix(20, 5)))
        assertEquals(3L, queue.droppedCount)

        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(5, slot.measurement.sourceId)
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(3, slot.measurement.sourceId)
        assertFalse(queue.pollUpTo(100, slot))
    }

    @Test
    fun poll_holdsFutureMeasurements() {
        val queue = MeasurementQueue(4)
        queue.submit(fix(10, 1))
        queue.submit(fix(50, 2))
        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(10, slot))
        assertFalse(queue.pollUpTo(49, slot))
        assertEquals(1, queue.size)
        assertEquals(1, slot.measurement.sourceId)
        assertTrue(queue.pollUpTo(50, slot))
        assertEquals(2, slot.measurement.sourceId)
    }

    @Test
    fun clear_removesAllAndResetsCounter() {
        val queue = MeasurementQueue(1)
        queue.submit(fix(1, 1))
        queue.submit(fix(2, 2))
        assertEquals(1L, queue.droppedCount)
        queue.clear()
        assertEquals(0, queue.size)
        assertEquals(0L, queue.droppedCount)
        assertFalse(queue.pollUpTo(Long.MAX_VALUE, MeasurementQueue.Slot()))
        assertTrue(queue.submit(fix(3, 3)))
        assertEquals(1, queue.size)
    }

    @Test
    fun capacityOne_keepsNewest() {
        val queue = MeasurementQueue(1)
        queue.submit(fix(10, 1))
        queue.submit(range(20, 2))
        assertEquals(1, queue.size)
        assertEquals(1L, queue.droppedCount)
        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(ExternalMeasurementKind.RANGE, slot.kind)
        assertEquals(2, slot.measurement.sourceId)
    }

    @Test
    fun submit_copiesValues() {
        val queue = MeasurementQueue(2)
        val m = fix(10, 1)
        queue.submit(m)
        m.set(99, 9, 9.0, 9.0, Double.NaN, COVARIANCE)
        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(10L, slot.positionFix.timestampNs)
        assertEquals(1.0, slot.positionFix.x, 0.0)
    }

    @Test
    fun submit_positionFixes_keepTheirProfile() {
        val queue = MeasurementQueue(2)
        val map = fix(10, 1)
        map.setProfile(2)
        val global = GlobalPositionFixMeasurement()
        global.setGeodetic(20L, 7, 0.5, -0.1, COVARIANCE, 30.0)
        global.setProfile(3)
        queue.submit(map)
        queue.submit(global)

        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(2, slot.positionFix.profile)
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(3, slot.globalFix.profile)
    }

    @Test
    fun submit_unsupportedType_returnsFalse() {
        val queue = MeasurementQueue(2)
        val other = object : ExternalMeasurement {
            override val timestampNs = 1L
            override val sourceId = 1
            override fun isValid() = true
        }
        assertFalse(queue.submit(other))
        assertEquals(0, queue.size)
        assertEquals(0L, queue.droppedCount)
    }

    @Test
    fun submit_globalFix_isQueuedAsPositionFixAndCopied() {
        val queue = MeasurementQueue(3)
        val global = GlobalPositionFixMeasurement()
        global.setGeodetic(20L, 7, 0.5, -0.1, COVARIANCE, 30.0)
        assertTrue(queue.submit(fix(30, 3)))
        assertTrue(queue.submit(global))
        assertTrue(queue.submit(range(10, 1)))
        // the queue keeps its own copy
        global.setGeodetic(99L, 9, 0.0, 0.0, COVARIANCE, 0.0)

        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertFalse(slot.isGlobal)
        assertTrue(queue.pollUpTo(100, slot))
        assertEquals(ExternalMeasurementKind.POSITION_FIX, slot.kind)
        assertTrue(slot.isGlobal)
        assertSame(slot.globalFix, slot.measurement)
        assertEquals(20L, slot.globalFix.timestampNs)
        assertEquals(7, slot.globalFix.sourceId)
        assertEquals(0.5, slot.globalFix.latitudeRadians, 0.0)
        assertEquals(30.0, slot.globalFix.heightMeters, 0.0)
        assertTrue(queue.pollUpTo(100, slot))
        assertFalse(slot.isGlobal)
        assertSame(slot.positionFix, slot.measurement)
        assertEquals(30L, slot.measurement.timestampNs)
    }

    @Test
    fun submit_overASlotOfAGlobalFix_clearsTheFlag() {
        val queue = MeasurementQueue(1)
        val global = GlobalPositionFixMeasurement()
        global.setEcef(10L, 1, 1.0, 2.0, 3.0, COVARIANCE)
        queue.submit(global)
        queue.submit(range(20, 2))

        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(100, slot))
        assertFalse(slot.isGlobal)
        assertSame(slot.range, slot.measurement)
    }

    @Test
    fun concurrent_everyMeasurementConsumedOnceOrDropped() {
        repeat(REPETITIONS) { rep ->
            val capacity = if (rep % 2 == 0) 16 else 1000
            val queue = MeasurementQueue(capacity)
            val total = SUBMITTERS * PER_SUBMITTER
            val seen = IntArray(total)
            val start = CountDownLatch(1)
            val done = CountDownLatch(SUBMITTERS)
            val producersFinished = AtomicBoolean(false)

            val threads = (0 until SUBMITTERS).map { t ->
                Thread {
                    val m = PositionFixMeasurement()
                    start.await()
                    for (i in 0 until PER_SUBMITTER) {
                        val id = t * PER_SUBMITTER + i
                        m.set((id % 97).toLong(), id, 0.0, 0.0, Double.NaN, COVARIANCE)
                        queue.submit(m)
                    }
                    done.countDown()
                }.also { it.start() }
            }
            val consumer = Thread {
                val slot = MeasurementQueue.Slot()
                while (true) {
                    val finished = producersFinished.get()
                    if (queue.pollUpTo(Long.MAX_VALUE, slot)) {
                        seen[slot.measurement.sourceId]++
                    } else if (finished) {
                        break
                    }
                }
            }
            consumer.start()
            start.countDown()
            done.await()
            producersFinished.set(true)
            threads.forEach { it.join() }
            consumer.join()

            val consumed = seen.count { it == 1 }
            assertTrue("duplicates", seen.all { it <= 1 })
            assertEquals(total.toLong(), consumed + queue.droppedCount)
            assertEquals(0, queue.size)
        }
    }

    @Test
    fun submitAndPoll_afterWarmUp_doNotAllocate() {
        val queue = MeasurementQueue(8)
        val fix = fix(1, 1)
        val range = range(2, 2)
        val slot = MeasurementQueue.Slot()

        fun cycle(i: Int) {
            queue.submit(if (i % 2 == 0) fix else range)
            queue.submit(fix)
            queue.pollUpTo(Long.MAX_VALUE, slot)
            queue.pollUpTo(Long.MAX_VALUE, slot)
            queue.size
            queue.droppedCount
        }
        repeat(20_000) { cycle(it) }

        assertEquals(0L, minAllocatedBytes { repeat(5_000) { cycle(it) } })
    }

    private fun fix(timestamp: Long, id: Int): PositionFixMeasurement {
        val m = PositionFixMeasurement()
        m.set(timestamp, id, id.toDouble(), 0.0, Double.NaN, COVARIANCE)
        return m
    }

    private fun range(timestamp: Long, id: Int): RangeMeasurement {
        val m = RangeMeasurement()
        m.set(timestamp, id, 1.0, 0.1, 0.0, 0.0)
        return m
    }

    private companion object {
        val COVARIANCE = covarianceMatrix(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

        const val SUBMITTERS = 4
        const val PER_SUBMITTER = 2_000
        const val REPETITIONS = 10
    }
}
