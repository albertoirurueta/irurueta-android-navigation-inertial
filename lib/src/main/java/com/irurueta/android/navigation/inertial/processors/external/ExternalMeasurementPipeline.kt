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

import com.irurueta.algebra.Matrix
import java.util.concurrent.atomic.AtomicLong
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Provider of the position block of the error covariance of the filter, in the local NED frame.
 * Implemented by the processor that owns the filter.
 */
internal fun interface PositionCovarianceSource {
    /**
     * Stores the 3x3 position covariance (m²) in the local NED frame.
     *
     * @param result 3x3 matrix that receives the covariance.
     * @return `true` if the covariance was stored, `false` when there is no filter.
     */
    fun fillPositionCovariance(result: Matrix): Boolean
}

/**
 * Provider of the current nominal position and velocity, in the local NED frame. Implemented by
 * the processor that owns the state, so that the pipeline can tell how much an updater moved it.
 */
internal fun interface NominalStateSource {
    /**
     * Stores the current north, east and down displacement (m) followed by the north, east and
     * down velocity (m/s).
     *
     * @param result array of 6 entries that receives the state.
     */
    fun fillNominalState(result: DoubleArray)
}

/**
 * Converts a position fix given in global coordinates into one in the map frame. Implemented by the
 * processor that owns the map frame, and called by [ExternalMeasurementPipeline.process] on the
 * thread that processes the samples.
 */
internal fun interface GlobalFixResolver {
    /**
     * Converts a global fix into a map fix.
     *
     * @param fix fix in global coordinates.
     * @param result receives the fix in the map frame, with the timestamp and source of [fix]. When
     * it cannot be computed it must be left not valid.
     * @return the map frame [result] is expressed in, which can be one the call has just created,
     * or `null` when there is no geo-referenced map and none can be created (then [result] is not
     * read).
     */
    fun resolve(fix: GlobalPositionFixMeasurement, result: PositionFixMeasurement): MapFrame?
}

/**
 * Hand-off and time alignment of the measurements that do not come from the sensors of the
 * device (position fixes and ranges to a located point, expressed in a map frame, and position
 * fixes in global coordinates).
 *
 * **Data flow.**
 * ```
 * enqueue (any thread) ──► MeasurementQueue (short lock, ordered by timestamp)
 * sensor thread, after sample t_k:  record(state at t_k)  then  process(t_k)
 *     pop every m with t_m <= t_k;  state_m = history.interpolate(t_m)
 *     innovation = z_m (in NED) - h(state_m)
 *     S = H P_current Hᵀ + R ;  nis = δzᵀ S⁻¹ δz
 *     updater?.update(...) ; listener?.onProcessed(result)
 * ```
 * Comparing the measurement with the state the device had when it was taken, instead of with the
 * current one, removes the bias `v * latency` of the innovation. The covariance used for the
 * normalised innovation is the current one, which is valid when the latency is much shorter than
 * the correlation time of the errors that make the position drift (about a second); the history
 * window bounds it (Groves 3.3.4 and 17.3).
 *
 * **Global position fix.** A [GlobalPositionFixMeasurement] is queued as it was given. When it is
 * processed, after the history check, the [GlobalFixResolver] of [process] converts it into a
 * [PositionFixMeasurement], and from then on it is treated as any map fix: the innovation, the
 * updater and the listener see the converted one. The map frame the resolver returns for a valid
 * converted fix is used for that fix and for every later measurement of the same call.
 *
 * **Position fix.** `δz = R p_map + t - p̂(t_m)` in NED, with 3 components or only north and east
 * for a 2D fix; `H = I` (or its horizontal rows); `R` is the fix covariance rotated to NED.
 *
 * **Range.** `δz = r - ‖p̂(t_m) - a‖` with `a` the located point converted to NED; `H = uᵀ` with
 * `u = (p̂ - a) / ‖p̂ - a‖`, and the variance is `σ_r² + uᵀ C_a u`. For a located point without
 * height (2D) the range is a horizontal distance: the down component of `p̂ - a` is left out of
 * the distance and of `u`, so the height of the device does not enter the innovation. When the distance to the point is below [MIN_RANGE_DISTANCE] the direction
 * is undefined and the measurement is rejected as invalid.
 *
 * **Counters and statuses.** A measurement is rejected at [enqueue] (returning `false` and
 * counted in [invalidCount]) when the pipeline has not received a sample yet, when it is not
 * valid, or when its timestamp is more than `maxFutureSeconds` after the last sample. Later,
 * [process] rejects as [MeasurementStatus.REJECTED_STALE] (older than the history window, counted
 * in [staleCount]), [MeasurementStatus.REJECTED_INVALID] (degenerate geometry or non finite
 * innovation, counted in [invalidCount]) or [MeasurementStatus.REJECTED_NOT_READY] (empty
 * history, counted in [invalidCount]) and [MeasurementStatus.REJECTED_NO_GEO_REFERENCE] (a
 * global fix without a geo-referenced map, counted in [invalidCount]; a converted fix that is not
 * valid is [MeasurementStatus.REJECTED_INVALID]), and accepts the rest ([processedCount]).
 *
 * **Stale measurements.** A measurement is stale when it is older than `historyWindowSeconds`
 * with respect to the last sample, whatever the number of states the history still holds (the
 * ring keeps more than the window at sampling rates below `1 / historyMinIntervalSeconds`).
 *
 * **Corrections.** When a correction is fed back to the nominal state, the stored history is
 * shifted by it ([shiftHistory]): the processor does it for its own feedback, and [process] does
 * it for whatever an updater changed besides that (the difference of the nominal state before
 * and after the update). The next measurement is then compared with corrected states, so the
 * same error is not corrected twice, and the position covariance is read again after an applied
 * update.
 *
 * **Past states.** [stateAt] gives the stored state of a past time with the same window rule.
 *
 * **Threading.** [enqueue] and the counters can be used from any thread. [record], [stateAt],
 * [process] and [reset] belong to the thread that processes the samples. Nothing is allocated
 * after construction.
 *
 * @property settings sizes and limits of the queue and the history.
 */
internal class ExternalMeasurementPipeline(val settings: ExternalMeasurementSettings) {

    /**
     * Number of measurements dropped because the queue was full.
     */
    val droppedCount: Long
        get() = queue.droppedCount

    /**
     * Number of measurements rejected as not valid or not ready.
     */
    val invalidCount: Long
        get() = invalid.get()

    /**
     * Number of measurements rejected because they were older than the history window.
     */
    val staleCount: Long
        get() = stale.get()

    /**
     * Number of measurements accepted and offered to the updater.
     */
    val processedCount: Long
        get() = processed.get()

    /**
     * Result of the last processed measurement, reused.
     */
    val result = ExternalMeasurementResult()

    /**
     * Unit vector, in NED, from the located point of the last processed range to the estimated
     * position (the transposed Jacobian of the range, `u`). It is valid, only on the thread that
     * processes measurements and for the duration of the updater call, after a range that was
     * not rejected as invalid; a horizontal range (point without height) has a zero down
     * component. Do not modify it.
     */
    val rangeUnitNed: DoubleArray
        get() = unit

    /**
     * Predicted distance, in meters, from the located point to the estimated position of the last
     * processed range (horizontal for a point without height). Valid as [rangeUnitNed].
     */
    var rangeDistance: Double = Double.NaN
        private set

    /**
     * Variance `R = σ² + uᵀ Σ_ap u` of the last processed range, in m², with `Σ_ap` the
     * covariance of the located point in NED. `NaN` when the pipeline has no covariance source
     * (no filter). Valid as [rangeUnitNed].
     */
    var rangeVariance: Double = Double.NaN
        private set

    /**
     * History of the nominal states, filled by the sensor thread.
     */
    val history = StateHistory(
        (settings.historyWindowSeconds * NANOS_PER_SECOND).toLong(),
        (settings.historyMinIntervalSeconds * NANOS_PER_SECOND).toLong().coerceAtLeast(1L)
    )

    /**
     * Queue of the pending measurements, filled by [enqueue] and drained by [process].
     */
    private val queue = MeasurementQueue(settings.queueCapacity)

    /**
     * Reusable slot that receives the measurement being processed.
     */
    private val slot = MeasurementQueue.Slot()

    /**
     * Reusable state interpolated from [history] at the time of the measurement.
     */
    private val state = ExternalHistoricState()

    /**
     * Map-to-NED transform derived from the map frame and the current alignment.
     */
    private val transform = ExternalFrameTransform()

    /**
     * Largest accepted time after the last sample, in nanoseconds.
     */
    private val maxFutureNs = (settings.maxFutureSeconds * NANOS_PER_SECOND).toLong()

    /**
     * Scratch unit vector, in NED, used to build the range Jacobian without allocating.
     */
    private val unit = DoubleArray(COMPONENTS)

    /**
     * Scratch point, in NED, of the located point of a range or a position fix.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * Scratch 3x3 covariance (m²) of the measurement, in NED.
     */
    private val measurementCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch 3x3 position covariance (m²) of the filter state, in NED.
     */
    private val stateCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch 3x3 innovation covariance `S = H P Hᵀ + R`; only its leading block of the size of
     * the innovation is used.
     */
    private val innovationCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Nominal position and velocity before an update, in NED.
     */
    private val stateBefore = DoubleArray(STATE_SIZE)

    /**
     * Nominal position and velocity after an update, in NED.
     */
    private val stateAfter = DoubleArray(STATE_SIZE)

    /**
     * Shift already applied to the history through [shiftHistory] during the current update.
     */
    private val shiftDuringUpdate = DoubleArray(STATE_SIZE)

    /**
     * Length of the history window, in nanoseconds.
     */
    private val windowNs = (settings.historyWindowSeconds * NANOS_PER_SECOND).toLong()

    /**
     * Number of measurements rejected as not valid, not ready or with degenerate geometry.
     */
    private val invalid = AtomicLong()

    /**
     * Number of measurements rejected because they were older than the history window.
     */
    private val stale = AtomicLong()

    /**
     * Number of measurements accepted and offered to the updater.
     */
    private val processed = AtomicLong()

    /**
     * Whether a sample has been recorded, so that measurements can be checked against it. It is
     * cleared by [reset].
     */
    @Volatile
    private var ready = false

    /**
     * Timestamp of the last recorded sample, in nanoseconds. Zero after [reset].
     */
    @Volatile
    private var lastSampleNs = 0L

    /**
     * Copies a measurement into the queue. Can be called from any thread.
     *
     * @param measurement position fix (map or global) or range.
     * @return `true` if it was queued, `false` if it was rejected (see the class documentation).
     */
    fun enqueue(measurement: ExternalMeasurement): Boolean {
        if (!ready || !measurement.isValid() ||
            measurement.timestampNs - lastSampleNs > maxFutureNs
        ) {
            invalid.incrementAndGet()
            return false
        }
        return queue.submit(measurement)
    }

    /**
     * Stores the state of a processed sample and enables [enqueue]. Sensor thread only.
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
    ) {
        history.record(timestampNs, dn, de, dd, vn, ve, vd, qa, qb, qc, qd)
        lastSampleNs = timestampNs
        ready = true
    }

    /**
     * Interpolates the state the history holds for a past time, with the window rule of
     * [process]: a time more than `historyWindowSeconds` before the last sample is
     * [StateHistory.Status.TOO_OLD] even when the ring still holds a state of that time, so that
     * the answer does not depend on the sampling rate. Does not allocate.
     *
     * The history is not thread safe: call this on the thread that processes the samples, or
     * under the lock that serialises them (the one of the estimator), never concurrently with
     * [record], [process], [shiftHistory], [restartHistory] or [reset].
     *
     * @param timestampNs time to evaluate, in nanoseconds, on the clock of the samples.
     * @param state snapshot that receives the interpolated state when the result is
     * [StateHistory.Status.OK]; untouched otherwise.
     * @return [StateHistory.Status.EMPTY] when no sample has been recorded since the construction,
     * the last [reset] or the last [restartHistory]; [StateHistory.Status.IN_FUTURE] when
     * [timestampNs] is after the last sample; [StateHistory.Status.TOO_OLD] when it is older than
     * the window or than the oldest stored state; [StateHistory.Status.OK] otherwise.
     */
    fun stateAt(timestampNs: Long, state: ExternalHistoricState): StateHistory.Status {
        if (!ready || history.size == 0) {
            return StateHistory.Status.EMPTY
        }
        val last = lastSampleNs
        if (timestampNs > last) {
            return StateHistory.Status.IN_FUTURE
        }
        if (last - timestampNs > windowNs) {
            return StateHistory.Status.TOO_OLD
        }
        return history.interpolate(timestampNs, state)
    }

    /**
     * Processes every queued measurement whose timestamp is not after [timestampNs]. Sensor
     * thread only. A global position fix is converted with [resolver] after the history check, so
     * a stale fix is never converted (and never creates a geo-reference).
     *
     * @param timestampNs time of the last sample in nanoseconds.
     * @param mapFrame map frame of the measurements.
     * @param alignment pose of the start frame in the map.
     * @param covariance provider of the position covariance in NED, or `null` when there is no
     * filter.
     * @param updater optional updater that applies the correction.
     * @param listener optional listener notified for every processed measurement.
     * @param stateSource provider of the current nominal state, used to shift the history by what
     * an updater changed, or `null` to not do it.
     * @param resolver converts the global position fixes, or `null` to reject them with
     * [MeasurementStatus.REJECTED_NO_GEO_REFERENCE].
     */
    fun process(
        timestampNs: Long,
        mapFrame: MapFrame,
        alignment: MapAlignment,
        covariance: PositionCovarianceSource?,
        updater: ExternalMeasurementUpdater?,
        listener: OnExternalMeasurementProcessedListener?,
        stateSource: NominalStateSource? = null,
        resolver: GlobalFixResolver? = null
    ) {
        var frame = mapFrame
        var haveCovariance = false
        var covarianceRead = false
        while (queue.pollUpTo(timestampNs, slot)) {
            val measurement = slot.measurement
            val latency = (timestampNs - measurement.timestampNs) * SECONDS_PER_NANO
            var historic = if (timestampNs - measurement.timestampNs > windowNs) {
                // older than the window, even if the ring still holds a state of that time
                StateHistory.Status.TOO_OLD
            } else {
                history.interpolate(measurement.timestampNs, state)
            }
            if (historic == StateHistory.Status.IN_FUTURE) {
                // cannot happen while record() precedes process(): the history reaches the last
                // sample. Kept as a guard: use the newest stored state
                historic = history.interpolate(history.newestTimestampNs, state)
            }
            var status = when (historic) {
                StateHistory.Status.OK -> MeasurementStatus.ACCEPTED
                StateHistory.Status.TOO_OLD -> MeasurementStatus.REJECTED_STALE
                else -> MeasurementStatus.REJECTED_NOT_READY
            }
            if (status == MeasurementStatus.ACCEPTED && slot.isGlobal) {
                val resolved = resolver?.resolve(slot.globalFix, slot.positionFix)
                if (resolved == null) {
                    status = MeasurementStatus.REJECTED_NO_GEO_REFERENCE
                } else {
                    // from here on it is an ordinary map fix
                    slot.isGlobal = false
                    if (slot.positionFix.isValid()) {
                        frame = resolved
                    } else {
                        status = MeasurementStatus.REJECTED_INVALID
                    }
                }
            }
            if (status != MeasurementStatus.ACCEPTED) {
                reject(measurement, status, latency)
            } else {
                if (!covarianceRead) {
                    haveCovariance = covariance?.fillPositionCovariance(stateCovariance) ?: false
                    covarianceRead = true
                }
                applyMeasurement(
                    slot.measurement,
                    frame,
                    alignment,
                    haveCovariance,
                    latency,
                    updater,
                    stateSource
                )
                if (result.updateApplied) {
                    // the update changed the covariance: read it again for the next measurement
                    covarianceRead = false
                }
            }
            listener?.onProcessed(result)
        }
    }

    /**
     * Adds a correction of the nominal state to every state of the history, so that later
     * measurements are compared with corrected states. Sensor thread only.
     *
     * @param dn correction of the north displacement in meters.
     * @param de correction of the east displacement in meters.
     * @param dd correction of the down displacement in meters.
     * @param dvn correction of the north velocity in m/s.
     * @param dve correction of the east velocity in m/s.
     * @param dvd correction of the down velocity in m/s.
     */
    fun shiftHistory(dn: Double, de: Double, dd: Double, dvn: Double, dve: Double, dvd: Double) {
        history.shift(dn, de, dd, dvn, dve, dvd)
        shiftDuringUpdate[0] += dn
        shiftDuringUpdate[1] += de
        shiftDuringUpdate[2] += dd
        shiftDuringUpdate[3] += dvn
        shiftDuringUpdate[4] += dve
        shiftDuringUpdate[5] += dvd
    }

    /**
     * Applies a rigid transform `p' = C p + t`, `v' = C v` of the local NED frame to every state
     * of the history, see [StateHistory.transform]. Does not allocate. Sensor thread only, and
     * not from inside an [ExternalMeasurementUpdater]: the change of the nominal state during an
     * update is read as a correction and added to the history.
     *
     * @param rotation row-major 3x3 rotation `C` from the previous NED frame to the new one.
     * @param translation translation `t` in meters, in the new frame, in NED order.
     * @throws IllegalArgumentException if [rotation] does not have 9 entries or [translation]
     * does not have 3.
     */
    fun transformHistory(rotation: DoubleArray, translation: DoubleArray) {
        history.transform(rotation, translation)
    }

    /**
     * Changes the queued measurements given in map coordinates, see
     * [MeasurementQueue.transformPending]. Used when the origin of the map moves. Does not
     * allocate.
     *
     * @param action change applied to every queued position fix and range in map coordinates.
     */
    fun transformPending(action: PendingMeasurementTransform) {
        queue.transformPending(action)
    }

    /**
     * Discards the history and keeps the queue and the counters. Used when the processor that
     * feeds this pipeline is replaced by a new one, whose states start again: measurements already
     * queued are kept and are processed, or rejected as stale, against the new history. Sensor
     * thread only (or with the samples stopped).
     */
    fun restartHistory() {
        history.clear()
    }

    /**
     * Discards queued measurements, the history and the counters.
     */
    fun reset() {
        ready = false
        lastSampleNs = 0L
        queue.clear()
        history.clear()
        invalid.set(0L)
        stale.set(0L)
        processed.set(0L)
    }

    /**
     * Gets the profile reported with the result of a measurement.
     *
     * @param measurement processed measurement.
     * @return profile of a range or of a position fix (map or global), 0 for any other type.
     */
    private fun profileOf(measurement: ExternalMeasurement): Int = when (measurement) {
        is RangeMeasurement -> measurement.profile
        is PositionFixMeasurement -> measurement.profile
        is GlobalPositionFixMeasurement -> measurement.profile
        else -> 0
    }

    /**
     * Records the rejection of a measurement: it is counted as stale or as invalid, and [result]
     * is set with the given status and latency. No innovation is computed and no update is made.
     *
     * @param measurement rejected measurement.
     * @param status reason of the rejection, see [MeasurementStatus].
     * @param latency age of the measurement with respect to the last sample, in seconds.
     */
    private fun reject(measurement: ExternalMeasurement, status: MeasurementStatus, latency: Double) {
        if (status == MeasurementStatus.REJECTED_STALE) {
            stale.incrementAndGet()
        } else {
            invalid.incrementAndGet()
        }
        result.set(
            slot.kind, measurement.sourceId, measurement.timestampNs, status, latency,
            profile = profileOf(measurement)
        )
    }

    /**
     * Computes the innovation of an accepted measurement against the historic state, its
     * normalised innovation squared when the covariance is available, and offers it to the
     * updater. The frame transform is refreshed first. Position fixes use
     * `δz = R p_map + t - p̂` in NED (north and east only for a 2D fix); ranges use
     * `δz = r - ‖p̂ - a‖`, with the Jacobian `u = (p̂ - a) / ‖p̂ - a‖`. Ranges closer than
     * [MIN_RANGE_DISTANCE] to the point are rejected as invalid.
     *
     * @param measurement measurement being applied, used for its source and timestamp.
     * @param mapFrame frame in which the measurement is expressed.
     * @param alignment current alignment of the map frame with the local NED frame.
     * @param haveCovariance whether the position covariance of the filter could be read, which
     * is required to compute the normalised innovation squared.
     * @param latency age of the measurement with respect to the last sample, in seconds.
     * @param updater updater that receives the innovation, or `null` to only compute it.
     * @param stateSource provider of the current nominal state, or `null`.
     */
    private fun applyMeasurement(
        measurement: ExternalMeasurement,
        mapFrame: MapFrame,
        alignment: MapAlignment,
        haveCovariance: Boolean,
        latency: Double,
        updater: ExternalMeasurementUpdater?,
        stateSource: NominalStateSource?
    ) {
        updateTransform(mapFrame, alignment)
        val size: Int
        var nis = Double.NaN
        if (slot.kind == ExternalMeasurementKind.POSITION_FIX) {
            val fix = slot.positionFix
            size = if (fix.is2D) 2 else COMPONENTS
            mapFrame.mapToLocalNed(
                fix.x, fix.y, if (fix.is2D) 0.0 else fix.height, alignment, point
            )
            for (i in 0 until size) {
                result.innovation[i] = point[i] - state.position[i]
            }
            if (haveCovariance) {
                mapFrame.rotateCovarianceMapToNed(fix.covariance, alignment, measurementCovariance)
                nis = normalisedInnovation(size, null)
            }
        } else {
            val range = slot.range
            size = 1
            mapFrame.mapToLocalNed(
                range.x, range.y, if (range.is2D) 0.0 else range.height, alignment, point
            )
            var sumSquares = 0.0
            for (i in 0 until COMPONENTS) {
                // a point without height gives a horizontal range: no down component
                unit[i] = if (range.is2D && i == DOWN) 0.0 else state.position[i] - point[i]
                sumSquares += unit[i] * unit[i]
            }
            val distance = sqrt(sumSquares)
            if (!(distance >= MIN_RANGE_DISTANCE)) {
                invalid.incrementAndGet()
                result.set(
                    slot.kind, measurement.sourceId, measurement.timestampNs,
                    MeasurementStatus.REJECTED_INVALID, latency, profile = profileOf(measurement)
                )
                return
            }
            for (i in 0 until COMPONENTS) {
                unit[i] /= distance
            }
            rangeDistance = distance
            rangeVariance = Double.NaN
            result.innovation[0] = range.rangeMeters - distance
            if (haveCovariance) {
                mapFrame.rotateCovarianceMapToNed(
                    range.pointCovariance, alignment, measurementCovariance
                )
                val variance = range.rangeStandardDeviation * range.rangeStandardDeviation
                var pointVariance = 0.0
                for (i in 0 until COMPONENTS) {
                    for (j in 0 until COMPONENTS) {
                        pointVariance += unit[i] * unit[j] * measurementCovariance.getElementAt(i, j)
                    }
                }
                rangeVariance = variance + pointVariance
                nis = normalisedInnovation(size, unit, variance)
            }
        }

        var applied = false
        if (updater != null) {
            stateSource?.fillNominalState(stateBefore)
            shiftDuringUpdate.fill(0.0)
            applied = updater.update(result.innovation, measurement, state, transform)
            if (applied && stateSource != null) {
                // shift the history by what the update changed and did not report itself
                stateSource.fillNominalState(stateAfter)
                for (i in 0 until STATE_SIZE) {
                    stateAfter[i] -= stateBefore[i] + shiftDuringUpdate[i]
                }
                history.shift(
                    stateAfter[0], stateAfter[1], stateAfter[2],
                    stateAfter[3], stateAfter[4], stateAfter[5]
                )
            }
        }
        processed.incrementAndGet()
        result.set(
            slot.kind, measurement.sourceId, measurement.timestampNs,
            MeasurementStatus.ACCEPTED, latency, size, nis, applied, profileOf(measurement)
        )
    }

    /**
     * Computes `δzᵀ S⁻¹ δz` with `S = H P Hᵀ + R`, where `H` is the identity rows of the first
     * [size] components (position fix) or the row [direction] (range, with [extraVariance] added).
     *
     * @param size number of leading position components of the fix, used when [direction] is null.
     * @param direction unit direction of the range in the map frame, or null for a position fix.
     * @param extraVariance variance added to `S` on top of the covariance of the filter, used only
     * for ranges.
     * @return the normalised innovation squared, or `NaN` when `S` is not invertible.
     */
    private fun normalisedInnovation(
        size: Int,
        direction: DoubleArray?,
        extraVariance: Double = 0.0
    ): Double {
        if (direction != null) {
            var s = extraVariance
            for (i in 0 until COMPONENTS) {
                for (j in 0 until COMPONENTS) {
                    s += direction[i] * direction[j] *
                            (stateCovariance.getElementAt(i, j) +
                                    measurementCovariance.getElementAt(i, j))
                }
            }
            val innovation = result.innovation[0]
            return if (s > 0.0 && s.isFinite()) innovation * innovation / s else Double.NaN
        }
        for (i in 0 until size) {
            for (j in 0 until size) {
                innovationCovariance.setElementAt(
                    i, j, stateCovariance.getElementAt(i, j) + measurementCovariance.getElementAt(i, j)
                )
            }
        }
        val s = innovationCovariance
        val v = result.innovation
        val s00 = s.getElementAt(0, 0)
        val value = when (size) {
            1 -> if (s00 > 0.0) v[0] * v[0] / s00 else Double.NaN
            2 -> {
                val s01 = s.getElementAt(0, 1)
                val s10 = s.getElementAt(1, 0)
                val s11 = s.getElementAt(1, 1)
                val det = s00 * s11 - s01 * s10
                if (abs(det) > 0.0) {
                    (s11 * v[0] * v[0] - (s01 + s10) * v[0] * v[1] + s00 * v[1] * v[1]) / det
                } else {
                    Double.NaN
                }
            }
            else -> {
                val s01 = s.getElementAt(0, 1)
                val s02 = s.getElementAt(0, 2)
                val s10 = s.getElementAt(1, 0)
                val s11 = s.getElementAt(1, 1)
                val s12 = s.getElementAt(1, 2)
                val s20 = s.getElementAt(2, 0)
                val s21 = s.getElementAt(2, 1)
                val s22 = s.getElementAt(2, 2)
                val c00 = s11 * s22 - s12 * s21
                val c01 = s12 * s20 - s10 * s22
                val c02 = s10 * s21 - s11 * s20
                val det = s00 * c00 + s01 * c01 + s02 * c02
                if (abs(det) > 0.0) {
                    val c10 = s02 * s21 - s01 * s22
                    val c11 = s00 * s22 - s02 * s20
                    val c12 = s01 * s20 - s00 * s21
                    val c20 = s01 * s12 - s02 * s11
                    val c21 = s02 * s10 - s00 * s12
                    val c22 = s00 * s11 - s01 * s10
                    // adjugate is the transpose of the cofactors
                    val q = v[0] * (c00 * v[0] + c10 * v[1] + c20 * v[2]) +
                            v[1] * (c01 * v[0] + c11 * v[1] + c21 * v[2]) +
                            v[2] * (c02 * v[0] + c12 * v[1] + c22 * v[2])
                    q / det
                } else {
                    Double.NaN
                }
            }
        }
        return if (value.isFinite()) value else Double.NaN
    }

    /**
     * Refreshes [transform] from the map frame and the alignment: its translation is the image of
     * the map origin and its rotation columns are the images of the three map axes, both in the
     * local NED frame.
     *
     * @param mapFrame frame that defines the map axes and origin.
     * @param alignment current alignment of the map frame with the local NED frame.
     */
    private fun updateTransform(mapFrame: MapFrame, alignment: MapAlignment) {
        mapFrame.mapToLocalNed(0.0, 0.0, 0.0, alignment, transform.translation)
        for (column in 0 until COMPONENTS) {
            mapFrame.mapToLocalNedVector(
                if (column == 0) 1.0 else 0.0,
                if (column == 1) 1.0 else 0.0,
                if (column == 2) 1.0 else 0.0,
                alignment,
                point
            )
            for (row in 0 until COMPONENTS) {
                transform.rotation.setElementAt(row, column, point[row])
            }
        }
    }

    /**
     * Constants of the pipeline: the distance below which a range is rejected, and the layout
     * and conversion constants of the position, the covariance and the time of the measurements.
     */
    companion object {
        /**
         * Distance to the located point, in meters, below which a range is rejected because the
         * direction of the Jacobian is undefined.
         */
        const val MIN_RANGE_DISTANCE = 0.05

        /**
         * Number of spatial components of a position: north, east and down.
         */
        private const val COMPONENTS = 3

        /**
         * Index of the down component of a NED vector.
         */
        private const val DOWN = 2

        /**
         * Number of entries of the nominal state read from the processor: position and velocity.
         */
        private const val STATE_SIZE = 6

        /**
         * Nanoseconds in one second, used to convert seconds into timestamps.
         */
        private const val NANOS_PER_SECOND = 1e9

        /**
         * Seconds in one nanosecond, used to convert timestamp differences into seconds.
         */
        private const val SECONDS_PER_NANO = 1e-9
    }
}
