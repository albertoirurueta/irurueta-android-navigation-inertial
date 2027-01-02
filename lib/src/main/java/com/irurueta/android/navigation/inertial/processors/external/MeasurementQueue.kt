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

/**
 * Change applied in place to a measurement that is still queued
 * ([MeasurementQueue.transformPending]).
 */
internal fun interface PendingMeasurementTransform {

    /**
     * Changes a queued measurement. It is called with the lock of the queue held, so it must be
     * short, must not call the queue and must not keep the instance, which belongs to the queue.
     * The timestamp must not change.
     *
     * @param measurement a [PositionFixMeasurement] or a [RangeMeasurement].
     */
    fun transform(measurement: ExternalMeasurement)
}

/**
 * Bounded, preallocated queue that hands external measurements (position fixes and ranges) from
 * the threads that produce them to the thread that consumes them, ordered by timestamp.
 *
 * **Storage.** At construction the queue allocates [capacity] slots, each holding one
 * [PositionFixMeasurement], one [GlobalPositionFixMeasurement], one [RangeMeasurement] and the
 * kind of the stored measurement (an object pool). A global fix is a
 * [ExternalMeasurementKind.POSITION_FIX] too: it is kept as given and converted to the map by the
 * consumer. [submit] and [pollUpTo] only copy values into or out of those preallocated
 * objects, so nothing is allocated per measurement.
 *
 * **Ordering.** Stored measurements are kept sorted by `timestampNs`; measurements with the same
 * timestamp keep their arrival order. Order is kept in a preallocated permutation of slot
 * indices, so insertion costs a search plus a shift of indices (at most [capacity] integers).
 *
 * **Threading model.** Any number of threads may call [submit]; a single consumer thread calls
 * [pollUpTo]. All state is guarded by one dedicated lock that is held only while copying one
 * measurement and shifting indices, never while a measurement is processed: the consumer copies
 * the measurement out into its own [Slot] and releases the lock before using it. [size],
 * [droppedCount] and [clear] take the same lock and can be called from any thread.
 *
 * **Behaviour when full.** If the queue already holds [capacity] measurements, [submit] discards
 * the oldest one and increments [droppedCount]: normally a stored measurement (the smallest
 * timestamp), and [submit] stores the new one and returns true; but when the new one is older
 * than everything stored it is the new one that is discarded, and [submit] returns false, so a
 * newer measurement is never evicted to keep an older one. Measurements newer than the limit given to [pollUpTo] stay in the
 * queue (they are held) until the consumer's clock reaches them.
 *
 * @property capacity maximum number of measurements stored at once; must be positive.
 * @throws IllegalArgumentException if [capacity] is not positive.
 */
class MeasurementQueue(val capacity: Int) {

    /**
     * Number of measurements currently stored.
     */
    val size: Int
        get() = synchronized(lock) { count }

    /**
     * Number of measurements discarded because the queue was full, since construction or the last
     * [clear]. Safe to read from any thread.
     */
    val droppedCount: Long
        get() = synchronized(lock) { dropped }

    /**
     * Lock that guards every access to the queue. It is held only for short operations.
     */
    private val lock = Any()

    /**
     * Preallocated slots that hold the queued measurements, indexed by slot number.
     */
    private val slots: Array<Slot>

    /**
     * Timestamp of each slot, in nanoseconds, kept apart from the slots so that the sorted order can
     * be searched without touching them.
     */
    private val timestamps: LongArray

    /**
     * Permutation of slot indices: the first [count] entries are the used slots sorted by
     * timestamp, the remaining ones are the free slots.
     */
    private val order: IntArray

    /**
     * Number of used slots, that is the number of queued measurements.
     */
    private var count = 0

    /**
     * Number of measurements dropped because the queue was full. Reset by [clear].
     */
    private var dropped = 0L

    init {
        require(capacity > 0) { "capacity must be positive" }
        slots = Array(capacity) { Slot() }
        timestamps = LongArray(capacity)
        order = IntArray(capacity) { it }
    }

    /**
     * Copies a measurement into the queue, keeping the queue ordered by timestamp (ties by
     * arrival). When the queue is full the oldest measurement, counting the new one, is dropped
     * and counted in [droppedCount]. Can be called from any thread; the lock is held only for the
     * copy.
     *
     * @param measurement measurement to copy; must be a [PositionFixMeasurement], a
     * [GlobalPositionFixMeasurement] or a [RangeMeasurement].
     * @return true if the measurement was stored; false if the queue is full and the measurement
     * is older than everything stored (it is counted in [droppedCount]), or if its type is not
     * supported (nothing is stored or counted).
     */
    fun submit(measurement: ExternalMeasurement): Boolean {
        if (measurement !is PositionFixMeasurement &&
            measurement !is GlobalPositionFixMeasurement &&
            measurement !is RangeMeasurement
        ) {
            return false
        }
        synchronized(lock) {
            if (count == capacity) {
                dropped++
                if (measurement.timestampNs < timestamps[order[0]]) {
                    // the new one is older than everything stored: it is the one dropped
                    return false
                }
                removeOldest()
            }
            val idx = order[count]
            val slot = slots[idx]
            slot.isGlobal = measurement is GlobalPositionFixMeasurement
            if (measurement is PositionFixMeasurement) {
                slot.kind = ExternalMeasurementKind.POSITION_FIX
                slot.positionFix.copyFrom(measurement)
            } else if (measurement is GlobalPositionFixMeasurement) {
                slot.kind = ExternalMeasurementKind.POSITION_FIX
                slot.globalFix.copyFrom(measurement)
            } else if (measurement is RangeMeasurement) {
                slot.kind = ExternalMeasurementKind.RANGE
                slot.range.copyFrom(measurement)
            }
            val ts = measurement.timestampNs
            timestamps[idx] = ts
            // find insertion position after any equal timestamp (ties by arrival)
            var pos = count
            while (pos > 0 && timestamps[order[pos - 1]] > ts) {
                order[pos] = order[pos - 1]
                pos--
            }
            order[pos] = idx
            count++
        }
        return true
    }

    /**
     * Removes the oldest measurement whose timestamp is not after [timestampNs] and copies it into
     * [slot]. Newer measurements stay in the queue. Intended for the single consumer thread; the
     * lock is released before returning, so [slot] can be processed without blocking submitters.
     *
     * @param timestampNs upper limit (inclusive) of the timestamp, in nanoseconds.
     * @param slot caller-owned reusable slot that receives the measurement.
     * @return true if a measurement was copied into [slot], false if there is none up to the
     * limit (the slot is left unchanged).
     */
    fun pollUpTo(timestampNs: Long, slot: Slot): Boolean {
        synchronized(lock) {
            if (count == 0 || timestamps[order[0]] > timestampNs) {
                return false
            }
            slot.copyFrom(slots[order[0]])
            removeOldest()
            return true
        }
    }

    /**
     * Removes all stored measurements and resets [droppedCount] to zero.
     */
    fun clear() {
        synchronized(lock) {
            count = 0
            dropped = 0L
        }
    }

    /**
     * Changes in place every measurement still queued that is expressed in map coordinates (map
     * position fixes and ranges), oldest first, for example to re-express it in a map with another
     * origin ([MapMeasurementConverter]). Global fixes are left as they are: their coordinates do
     * not depend on the map. The whole pass is done with the lock held, so submitters wait for it
     * and every measurement is either changed or submitted after the change. Order and counters
     * are kept, and nothing is allocated if [action] does not allocate.
     *
     * @param action change to apply to each measurement.
     */
    internal fun transformPending(action: PendingMeasurementTransform) {
        synchronized(lock) {
            for (i in 0 until count) {
                val slot = slots[order[i]]
                if (!slot.isGlobal) {
                    action.transform(slot.measurement)
                }
            }
        }
    }

    /**
     * Removes the first used entry of [order] and moves its index to the first free position.
     * Must be called with the lock held and a non-empty queue.
     */
    private fun removeOldest() {
        val idx = order[0]
        System.arraycopy(order, 1, order, 0, count - 1)
        count--
        order[count] = idx
    }

    /**
     * Reusable, caller-owned holder of one external measurement taken from the queue.
     *
     * Preallocates one [PositionFixMeasurement], one [GlobalPositionFixMeasurement] and one
     * [RangeMeasurement]; [kind] says which one holds the current values, and [measurement] gives
     * it (a position fix is either the map one or the global one).
     *
     * @property kind kind of the measurement currently held.
     * @property positionFix holds the values when [kind] is
     * [ExternalMeasurementKind.POSITION_FIX] and the fix was given in the map frame.
     * @property globalFix holds the values when [kind] is
     * [ExternalMeasurementKind.POSITION_FIX] and the fix was given in global coordinates.
     * @property range holds the values when [kind] is [ExternalMeasurementKind.RANGE].
     */
    class Slot {

        var kind: ExternalMeasurementKind = ExternalMeasurementKind.POSITION_FIX
            internal set

        /**
         * True when the held position fix is [globalFix] instead of [positionFix]. It is cleared by
         * the consumer once it has converted the global fix into [positionFix].
         */
        internal var isGlobal: Boolean = false

        val positionFix: PositionFixMeasurement = PositionFixMeasurement()

        val globalFix: GlobalPositionFixMeasurement = GlobalPositionFixMeasurement()

        val range: RangeMeasurement = RangeMeasurement()

        /**
         * Measurement currently held, according to [kind].
         */
        val measurement: ExternalMeasurement
            get() = when {
                kind != ExternalMeasurementKind.POSITION_FIX -> range
                isGlobal -> globalFix
                else -> positionFix
            }

        /**
         * Copies the kind and the held measurement of another slot into this one.
         *
         * @param other slot to copy from.
         */
        internal fun copyFrom(other: Slot) {
            kind = other.kind
            isGlobal = other.isGlobal
            when {
                kind != ExternalMeasurementKind.POSITION_FIX -> range.copyFrom(other.range)
                isGlobal -> globalFix.copyFrom(other.globalFix)
                else -> positionFix.copyFrom(other.positionFix)
            }
        }
    }
}
