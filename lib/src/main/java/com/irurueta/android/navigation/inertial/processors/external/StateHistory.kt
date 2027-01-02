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

import kotlin.math.ceil
import kotlin.math.sqrt

/**
 * Fixed-size ring buffer with the recent local pose (position, velocity and attitude) of the
 * processor, used to compare a delayed external measurement with the state the processor had when
 * the measurement was taken instead of with the current one (otherwise the innovation is biased by
 * `v * latency`).
 *
 * Samples are kept only when at least [minIntervalNs] has passed since the last kept one, so the
 * buffer covers [windowNs] with `ceil(windowNs / minIntervalNs) + 2` entries, all preallocated at
 * construction. When full, the oldest entry is overwritten. A sample that arrives sooner than
 * [minIntervalNs] is still stored as a *provisional* newest entry, which the next sample replaces,
 * so that the history always reaches the time of the last sample and a measurement taken just
 * before it is interpolated up to it instead of being compared with an older state. [record] and
 * [interpolate] never allocate.
 *
 * [interpolate] evaluates the pose at any time between the oldest and the newest stored entry:
 * position and velocity linearly, `x(t) = x0 + (x1 - x0) * (t - t0) / (t1 - t0)`, and the attitude
 * with normalised linear interpolation (nlerp) along the shortest arc (the second quaternion is
 * negated if the dot product is negative, and the result is normalised). The result is exact at the
 * stored timestamps. Between samples, the position error of the linear interpolation of a
 * trajectory with constant acceleration `a` is at most `a * h^2 / 8` for a spacing `h` (for
 * example 2 micrometers for `a = 4 m/s^2` and `h = 2 ms`), and nlerp deviates from the constant angular
 * speed arc by a few percent of the step angle at most for steps below 90 degrees, negligible for
 * sensor spacing.
 *
 * Frames and units: position and velocity are in the local NED frame (meters, m/s, same fields as
 * `LocalPoseProcessor.dn/de/dd`); the quaternion is stored as `(a, b, c, d)` with `a` the scalar
 * part and `(b, c, d)` the vector part (the convention of the irurueta `Quaternion`) and is
 * not interpreted. Timestamps are nanoseconds and must be
 * strictly increasing.
 *
 * This class is not thread safe: it must be used from the thread that processes the sensor samples.
 *
 * @property windowNs time span to cover, in nanoseconds. Must be positive.
 * @property minIntervalNs minimum time between stored entries, in nanoseconds. Must be positive.
 * @throws IllegalArgumentException if [windowNs] or [minIntervalNs] is not positive.
 */
class StateHistory(val windowNs: Long, val minIntervalNs: Long) {

    /**
     * Number of entries the ring can hold.
     */
    val capacity: Int

    /**
     * Number of entries currently stored.
     */
    var size: Int = 0
        private set

    /**
     * Timestamp of the oldest stored entry in nanoseconds, or [Long.MAX_VALUE] when empty.
     */
    val oldestTimestampNs: Long
        get() = if (size == 0) Long.MAX_VALUE else timestamps[head]

    /**
     * Timestamp of the newest stored entry in nanoseconds, or [Long.MIN_VALUE] when empty.
     */
    val newestTimestampNs: Long
        get() = if (size == 0) Long.MIN_VALUE else timestamps[physical(size - 1)]

    /**
     * Timestamp of each stored state, in nanoseconds, in a ring buffer of [capacity] entries.
     */
    private val timestamps: LongArray

    /**
     * Positions of the stored states in NED, 3 entries per state, in meters.
     */
    private val positions: DoubleArray

    /**
     * Velocities of the stored states in NED, 3 entries per state, in m/s.
     */
    private val velocities: DoubleArray

    /**
     * Attitude quaternions of the stored states, 4 entries per state.
     */
    private val attitudes: DoubleArray

    /**
     * Index of the oldest entry in the ring.
     */
    private var head = 0

    /**
     * Scratch quaternion `(a, b, c, d)` of the interpolation.
     */
    private val attitudeScratch = DoubleArray(4)

    /**
     * Whether the newest entry is provisional: it arrived sooner than [minIntervalNs] after the
     * last kept one, so the next sample replaces it.
     */
    private var provisional = false

    /**
     * Timestamp of the newest entry that is not provisional, in nanoseconds.
     */
    private var keptNewestNs = 0L

    init {
        require(windowNs > 0L) { "windowNs must be positive" }
        require(minIntervalNs > 0L) { "minIntervalNs must be positive" }
        capacity = ceil(windowNs.toDouble() / minIntervalNs.toDouble()).toInt() + 2
        timestamps = LongArray(capacity)
        positions = DoubleArray(capacity * 3)
        velocities = DoubleArray(capacity * 3)
        attitudes = DoubleArray(capacity * 4)
    }

    /**
     * Stores a sample if at least [minIntervalNs] has passed since the newest stored one,
     * overwriting the oldest entry when the ring is full. Does not allocate.
     *
     * @param timestampNs time of the sample in nanoseconds.
     * @param dn north displacement from the start in meters.
     * @param de east displacement from the start in meters.
     * @param dd down displacement from the start in meters.
     * @param vn north velocity in m/s.
     * @param ve east velocity in m/s.
     * @param vd down velocity in m/s.
     * @param qa scalar component of the attitude quaternion.
     * @param qb first component of the vector part of the attitude quaternion.
     * @param qc second component of the vector part of the attitude quaternion.
     * @param qd third component of the vector part of the attitude quaternion.
     * @return true if the sample was kept, false if it was decimated: it is then only the
     * provisional newest entry until the next sample, or it was ignored because its timestamp is
     * not after the newest one.
     */
    fun record(
        timestampNs: Long,
        dn: Double,
        de: Double,
        dd: Double,
        vn: Double,
        ve: Double,
        vd: Double,
        qa: Double,
        qb: Double,
        qc: Double,
        qd: Double
    ): Boolean {
        if (size > 0 && timestampNs <= newestTimestampNs) {
            return false
        }
        val keep = size == 0 || timestampNs - keptNewestNs >= minIntervalNs
        val index: Int
        if (provisional) {
            // the newest entry was only provisional: this sample takes its place
            index = physical(size - 1)
        } else if (size < capacity) {
            index = physical(size)
            size++
        } else {
            index = head
            head = (head + 1) % capacity
        }
        provisional = !keep
        if (keep) {
            keptNewestNs = timestampNs
        }
        timestamps[index] = timestampNs
        val p = index * 3
        positions[p] = dn
        positions[p + 1] = de
        positions[p + 2] = dd
        velocities[p] = vn
        velocities[p + 1] = ve
        velocities[p + 2] = vd
        val q = index * 4
        attitudes[q] = qa
        attitudes[q + 1] = qb
        attitudes[q + 2] = qc
        attitudes[q + 3] = qd
        return keep
    }

    /**
     * Adds a correction to the position and the velocity of every stored entry. Does not allocate.
     *
     * It is used when a correction is fed back to the nominal state (a zero update or an external
     * measurement update): the stored states carry the error that was just removed, so without the
     * shift the next delayed measurement would be compared with uncorrected states and the same
     * error would be corrected twice. The same correction is applied to every entry, which assumes
     * that the error changed little over the window (the approximation of the time alignment).
     *
     * @param dn correction of the north displacement in meters.
     * @param de correction of the east displacement in meters.
     * @param dd correction of the down displacement in meters.
     * @param dvn correction of the north velocity in m/s.
     * @param dve correction of the east velocity in m/s.
     * @param dvd correction of the down velocity in m/s.
     */
    fun shift(dn: Double, de: Double, dd: Double, dvn: Double, dve: Double, dvd: Double) {
        for (logical in 0 until size) {
            val p = physical(logical) * 3
            positions[p] += dn
            positions[p + 1] += de
            positions[p + 2] += dd
            velocities[p] += dvn
            velocities[p + 1] += dve
            velocities[p + 2] += dvd
        }
    }

    /**
     * Applies a rigid transform of the local NED frame to every stored entry, the provisional
     * newest one included: positions become `p' = C p + t` and velocities `v' = C v`. Does not
     * allocate.
     *
     * It is used when the local NED frame itself changes, as when a map is re-anchored, so that
     * states stored before and after the change are expressed in the same frame. Since positions
     * and velocities are interpolated linearly, interpolating after the transform is the same as
     * transforming the interpolated state. The attitudes are not changed: `C` is a small tilt
     * between the down directions of the two frames, and the stored attitudes are kept as they
     * were recorded. Timestamps and decimation are not affected.
     *
     * The matrix is applied as given: it is not checked to be a rotation.
     *
     * @param rotation row-major 3x3 rotation `C` from the previous NED frame to the new one.
     * @param translation translation `t` in meters, in the new frame, in NED order.
     * @throws IllegalArgumentException if [rotation] does not have 9 entries or [translation]
     * does not have 3.
     */
    fun transform(rotation: DoubleArray, translation: DoubleArray) {
        require(rotation.size == 9) { "rotation must have 9 entries" }
        require(translation.size == 3) { "translation must have 3 entries" }
        for (logical in 0 until size) {
            val p = physical(logical) * 3
            rotate(rotation, positions, p)
            positions[p] += translation[0]
            positions[p + 1] += translation[1]
            positions[p + 2] += translation[2]
            rotate(rotation, velocities, p)
        }
    }

    /**
     * Removes all the stored entries.
     */
    fun clear() {
        size = 0
        head = 0
        provisional = false
        keptNewestNs = 0L
    }

    /**
     * Interpolates the stored pose at the given time. Does not allocate.
     *
     * @param timestampNs time to evaluate in nanoseconds.
     * @param result snapshot where timestamp, position, velocity and the normalised attitude
     * quaternion are written when the status is [Status.OK]; untouched otherwise.
     * @param attitude optional array of 4 entries where the normalised attitude quaternion
     * `(a, b, c, d)` is also written when the status is [Status.OK].
     * @return [Status.OK], [Status.TOO_OLD] if [timestampNs] is before the oldest stored entry,
     * [Status.IN_FUTURE] if it is after the newest one, or [Status.EMPTY] if nothing is stored.
     * @throws IllegalArgumentException if [attitude] is not null and does not have 4 entries.
     */
    fun interpolate(
        timestampNs: Long,
        result: ExternalHistoricState,
        attitude: DoubleArray? = null
    ): Status {
        require(attitude == null || attitude.size == 4) { "attitude must have 4 entries" }
        if (size == 0) {
            return Status.EMPTY
        }
        if (timestampNs < timestamps[head]) {
            return Status.TOO_OLD
        }
        if (timestampNs > newestTimestampNs) {
            return Status.IN_FUTURE
        }

        // find the greatest logical index lo with timestamp <= timestampNs
        var lo = 0
        var hi = size - 1
        while (lo < hi) {
            val mid = (lo + hi + 1) ushr 1
            if (timestamps[physical(mid)] <= timestampNs) {
                lo = mid
            } else {
                hi = mid - 1
            }
        }
        val i0 = physical(lo)
        val t0 = timestamps[i0]
        val i1 = if (lo + 1 < size && t0 != timestampNs) physical(lo + 1) else i0
        val t1 = timestamps[i1]
        val f = if (i1 == i0) 0.0 else (timestampNs - t0).toDouble() / (t1 - t0).toDouble()

        result.timestampNs = timestampNs
        for (k in 0 until 3) {
            val p0 = positions[i0 * 3 + k]
            result.position[k] = p0 + (positions[i1 * 3 + k] - p0) * f
            val v0 = velocities[i0 * 3 + k]
            result.velocity[k] = v0 + (velocities[i1 * 3 + k] - v0) * f
        }
        nlerp(i0 * 4, i1 * 4, f, attitudeScratch)
        result.attitude.a = attitudeScratch[0]
        result.attitude.b = attitudeScratch[1]
        result.attitude.c = attitudeScratch[2]
        result.attitude.d = attitudeScratch[3]
        attitude?.let { attitudeScratch.copyInto(it) }
        return Status.OK
    }

    /**
     * Maps a logical index, 0 for the oldest stored state, to its physical position in the ring
     * buffer.
     *
     * @param logicalIndex logical index of the state, from 0 (oldest) to size - 1 (newest).
     * @return physical index of the state in the ring buffer.
     */
    private fun physical(logicalIndex: Int): Int = (head + logicalIndex) % capacity

    /**
     * Multiplies in place a stored 3D vector by a rotation matrix, without allocating.
     *
     * @param rotation row-major 3x3 matrix.
     * @param values buffer that holds the vector.
     * @param offset index of the first component of the vector in [values].
     */
    private fun rotate(rotation: DoubleArray, values: DoubleArray, offset: Int) {
        val x = values[offset]
        val y = values[offset + 1]
        val z = values[offset + 2]
        values[offset] = rotation[0] * x + rotation[1] * y + rotation[2] * z
        values[offset + 1] = rotation[3] * x + rotation[4] * y + rotation[5] * z
        values[offset + 2] = rotation[6] * x + rotation[7] * y + rotation[8] * z
    }

    /**
     * Normalised linear interpolation of two stored quaternions, written into [out] without
     * allocating. The sign of the second quaternion is flipped when needed so that the short arc
     * is taken, and the result is normalised. With `f = 0` the first quaternion is copied.
     *
     * @param q0 offset of the first quaternion in the attitude buffer.
     * @param q1 offset of the second quaternion in the attitude buffer.
     * @param f interpolation factor in `[0, 1]`.
     * @param out array of 4 entries that receives the interpolated quaternion.
     */
    private fun nlerp(q0: Int, q1: Int, f: Double, out: DoubleArray) {
        if (f == 0.0) {
            for (k in 0 until 4) {
                out[k] = attitudes[q0 + k]
            }
            return
        }
        var dot = 0.0
        for (k in 0 until 4) {
            dot += attitudes[q0 + k] * attitudes[q1 + k]
        }
        val sign = if (dot < 0.0) -1.0 else 1.0
        var norm = 0.0
        for (k in 0 until 4) {
            val v = (1.0 - f) * attitudes[q0 + k] + f * sign * attitudes[q1 + k]
            out[k] = v
            norm += v * v
        }
        norm = sqrt(norm)
        if (norm > 0.0) {
            for (k in 0 until 4) {
                out[k] /= norm
            }
        } else {
            for (k in 0 until 4) {
                out[k] = attitudes[q0 + k]
            }
        }
    }

    /**
     * Result of [interpolate].
     */
    enum class Status {
        /**
         * The requested time is inside the stored span and the result was written.
         */
        OK,

        /**
         * The requested time is before the oldest stored entry.
         */
        TOO_OLD,

        /**
         * The requested time is after the newest stored entry.
         */
        IN_FUTURE,

        /**
         * Nothing is stored.
         */
        EMPTY
    }
}
