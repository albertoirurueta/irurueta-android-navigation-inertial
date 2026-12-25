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

import android.os.SystemClock
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import kotlin.math.max

/**
 * Wires one fused location run: RTT ranges, the Wi-Fi only solver, the estimator, the recorder and
 * the checkpoint scoring, and publishes a [FusedLocationUiState] at a coalesced rate.
 *
 * Ranges arrive on the thread of the [RttRangingSource] and are submitted to the estimator without
 * waiting (the estimator queues them and compares them with the state at their own timestamp).
 * Only one kind of measurement is submitted, ranges or fixes, per [FusedLocationOptions.source], so
 * the information is never counted twice; changing [options] while running restarts the estimator
 * because the update mode of the filter is fixed at construction.
 *
 * Every range is also stored (latest per access point, up to [FusedLocationOptions.solverWindowSeconds]
 * old) and solved with [WifiPositionSolver] to give the Wi-Fi only position displayed next to the
 * fused one.
 *
 * @property plan floor plan: map frame, access points and checkpoints.
 * @param source ranging source; its listener is owned by the session.
 * @param estimatorFactory creates the estimator of each run.
 * @param clockNs monotonic clock in nanoseconds (`elapsedRealtimeNanos` base), injectable for tests.
 * @param poster posts a state refresh to the UI thread, coalescing bursts; defaults to
 * [UiThreadCoalescer].
 */
class FusedLocationSession(
    val plan: FusedFloorPlan,
    private val source: RttRangingSource,
    private val estimatorFactory: FusionEstimatorFactory,
    private val clockNs: () -> Long = { SystemClock.elapsedRealtimeNanos() },
    private val poster: ((() -> Unit) -> Unit)? = null
) {

    /**
     * Options of the run. Setting them while running restarts the estimator and clears the
     * accumulated state.
     */
    var options: FusedLocationOptions = FusedLocationOptions()
        set(value) {
            val wasRunning = running
            if (wasRunning) {
                stop()
            }
            field = value
            synchronized(recorderLock) {
                recorder?.let { recordOptions(it) }
            }
            clearState()
            if (wasRunning) {
                start()
            }
        }

    /**
     * Listener of the published state, called on the thread of [poster] (the UI thread by default).
     */
    @Volatile
    var stateListener: ((FusedLocationUiState) -> Unit)? = null

    /**
     * Latest published state.
     */
    @Volatile
    var state: FusedLocationUiState = FusedLocationUiState()
        private set

    /**
     * Whether the session is running.
     */
    @Volatile
    var running: Boolean = false
        private set

    /**
     * Number of recording lines that could not be written (non increasing timestamps or I/O errors).
     */
    @Volatile
    var recordingErrorCount: Long = 0L
        private set

    /** Guards the accumulated state, which the ranging, sensor and UI threads share. */
    private val lock = Any()

    /** Guards the recorder, which is not thread safe and is written from several threads. */
    private val recorderLock = Any()

    /** Coalesces the state refreshes posted to the UI thread; `null` when [poster] is given. */
    private val coalescer: UiThreadCoalescer? = if (poster == null) UiThreadCoalescer() else null

    /** Posts a state refresh to the UI thread, through [poster] or else through [coalescer]. */
    private val post: ((() -> Unit) -> Unit) = poster ?: { update -> coalescer?.post(update) }

    /** Measures the rate of the fused output from the timestamps of the processed poses. */
    private val rateMeter = SampleRateMeter()

    /**
     * Limits the refreshes of the state caused by poses: each one redraws the whole screen, and at the
     * sensor rate the main thread would never be idle. Used by the sensor thread while running.
     */
    private val refreshLimiter = RateLimiter(RateLimiter.TEXT_INTERVAL_NANOS)

    /** Horizontal errors of the checkpoints scored so far, per source. */
    private val checkpointErrors = CheckpointErrors()

    /** Access points of the plan by identifier. */
    private val accessPoints = plan.accessPoints.associateBy { it.id }

    /** Access points of the plan by identifier in lower case, to match the BSSID Android reports. */
    private val accessPointsByLowercaseId = plan.accessPoints.associateBy { it.id.lowercase() }

    /** Identifier given to the estimator for each access point: its 1-based position in the plan. */
    private val sourceIds = plan.accessPoints.withIndex().associate { it.value.id to it.index + 1 }

    /** Covariance of the position of each access point that has a known sigma, by identifier. */
    private val locationCovariances = HashMap<String, Matrix>()

    /** Latest range received from each access point, by identifier. */
    private val latest = HashMap<String, RttRange>()

    /** Ranges given to [WifiPositionSolver] on each solve, reused to avoid allocation. */
    private val solverRanges = ArrayList<WifiRange>()

    /** Wi-Fi only position solver. */
    private val solver = WifiPositionSolver()

    /** Horizontal 2x2 covariance of the position fix submitted to the estimator, reused. */
    private val fixCovariance = Matrix(FIX_SIZE, FIX_SIZE)

    /** Scratch fused position read from the estimator, `(x, y, height)`, reused. */
    private val position = DoubleArray(POSITION_SIZE)

    /** Scratch row-major 3x3 covariance of the fused position read from the estimator, reused. */
    private val covariance = DoubleArray(COVARIANCE_SIZE)

    /** Scratch row-major 3x3 covariance of the fix written to the recorder, reused. */
    private val fixRecordCovariance = DoubleArray(COVARIANCE_SIZE)

    /** Scratch position of the fix written to the recorder, `(x, y, height)`, reused. */
    private val fixRecordPosition = DoubleArray(POSITION_SIZE)

    /** Estimator of the current run, or `null` while stopped. */
    private var estimator: FusionEstimator? = null

    /** Recorder set with [setRecorder], or `null`. It is guarded by [recorderLock]. */
    private var recorder: SensorRecordingWriter? = null

    /** Latest Wi-Fi only position, not available until a solve succeeds. It is guarded by [lock]. */
    private var wifi = MapEstimate()

    /** Timestamp in nanoseconds of the newest range used by the solve that produced [wifi]. */
    private var wifiTimestampNs = 0L

    /** Session clock time of the last range, in nanoseconds, or [Long.MIN_VALUE] if none. */
    private var lastMeasurementNs = Long.MIN_VALUE

    /** Number of ranges received since the last reset. */
    private var rangeCount = 0L

    /** Number of external measurements accepted by the filter since the last reset. */
    @Volatile
    private var acceptedCount = 0L

    /** Normalised innovation squared of the last range, `NaN` if none. */
    @Volatile
    private var lastRangeInnovation = Double.NaN

    /** Normalised innovation squared of the last position fix, `NaN` if none. */
    @Volatile
    private var lastFixInnovation = Double.NaN

    init {
        for (ap in plan.accessPoints) {
            val sigma = ap.sigmaMeters
            if (sigma != null && sigma > 0.0) {
                val m = Matrix(LOCATION_SIZE, LOCATION_SIZE)
                val variance = sigma * sigma
                for (i in 0 until LOCATION_SIZE) {
                    m.setElementAt(i, i, variance)
                }
                locationCovariances[ap.id] = m
            }
        }
        source.listener = RttRangingSource.Listener { onRanges(it) }
    }

    /**
     * Sets the recorder that receives the options, access points, ranges, fixes and checkpoints (and the
     * sensor lines given to [recordSensor]). It is owned by the caller, which closes it. The
     * options and the access points are written when it is set, and the options again when they change.
     *
     * @param writer recorder or `null` to stop recording.
     */
    fun setRecorder(writer: SensorRecordingWriter?) {
        synchronized(recorderLock) {
            recorder = writer
            if (writer != null) {
                recordingErrorCount = 0L
                recordOptions(writer)
                for (ap in plan.accessPoints) {
                    record {
                        writer.writeAccessPoint(ap.id, doubleArrayOf(ap.x, ap.y, ap.z), ap.sigmaMeters ?: 0.0)
                    }
                }
            }
        }
    }

    /**
     * Writes the current options to a recorder, followed by the `yDown` flag of the map frame of the
     * plan: the access points, fixes and checkpoints of a recording are in that frame, and a replay
     * cannot tell a mirrored map from the coordinates alone. Called with [recorderLock] held.
     *
     * @param writer recorder.
     */
    private fun recordOptions(writer: SensorRecordingWriter) {
        val now = clockNs()
        for ((name, value) in options.recordedValues()) {
            record { writer.writeOption(now, name, value) }
        }
        record { writer.writeOption(now, Y_DOWN_OPTION, plan.mapFrame.yDown.toString()) }
    }

    /**
     * Writes a sensor event to the recorder, if any, serialised with the radio lines (the writer is
     * not thread safe).
     *
     * @param sensorType sensor type identifier.
     * @param timestampNs timestamp in nanoseconds.
     * @param values 3 sensor values.
     * @param bias optional 3 bias values.
     */
    fun recordSensor(sensorType: String, timestampNs: Long, values: FloatArray, bias: FloatArray? = null) {
        synchronized(recorderLock) {
            val writer = recorder ?: return
            record { writer.write(sensorType, timestampNs, values, bias) }
        }
    }

    /**
     * Starts the estimator and the ranging source. Does nothing if already running.
     *
     * @return `true` if running after the call.
     */
    fun start(): Boolean {
        if (running) {
            return true
        }
        val created = estimatorFactory.create(plan, options)
        created.externalMeasurementListener = { onProcessed(it) }
        created.poseListener = { onPose(it) }
        estimator = created
        refreshLimiter.reset()
        solver.planarHeight = options.deviceHeightMeters
        if (!created.start()) {
            estimator = null
            return false
        }
        running = true
        source.start()
        publish()
        return true
    }

    /**
     * Stops the ranging source and the estimator. The last state remains published.
     */
    fun stop() {
        if (!running) {
            return
        }
        running = false
        source.stop()
        estimator?.stop()
        coalescer?.cancel()
        estimator = null
        publish()
    }

    /**
     * Clears the accumulated state (positions, counters, innovations, checkpoint errors and the rate)
     * and restarts the estimator if running.
     */
    fun reset() {
        val wasRunning = running
        if (wasRunning) {
            stop()
        }
        clearState()
        if (wasRunning) {
            start()
        } else {
            publish()
        }
    }

    /**
     * Scores the current Wi-Fi only and fused positions against a checkpoint of the plan and writes a
     * checkpoint line to the recorder. A Wi-Fi only position older than [MAX_WIFI_AGE_SECONDS] is not scored,
     * and neither is the fused one until the map is aligned, when it is not a position in the map.
     *
     * @param id checkpoint id.
     * @return `true` if the checkpoint exists in the plan.
     */
    fun markCheckpoint(id: String): Boolean {
        val checkpoint = plan.checkpoints.firstOrNull { it.id == id } ?: return false
        val now = clockNs()
        synchronized(lock) {
            if (isWifiRecent(now)) {
                checkpointErrors.add(CheckpointErrors.Source.WIFI, wifi.x, wifi.y, checkpoint.x, checkpoint.y)
            }
            val e = estimator
            if (e != null && isInMap(e)) {
                e.getMapPosition(position)
                if (position[0].isFinite() && position[1].isFinite()) {
                    checkpointErrors.add(
                        CheckpointErrors.Source.FUSED, position[0], position[1], checkpoint.x, checkpoint.y
                    )
                }
            }
        }
        synchronized(recorderLock) {
            val writer = recorder
            if (writer != null) {
                record { writer.writeCheckpoint(now, id) }
            }
        }
        publish()
        return true
    }

    /**
     * Handles the ranges of one ranging result. They are stored and solved together for the Wi-Fi only
     * position and written to the recorder. With [FusionSource.RANGES] they are submitted to the estimator.
     * The Wi-Fi only position is submitted as a fix with both sources: with [FusionSource.RANGES] the
     * estimator uses it only to find the alignment of the map, without which it ignores every range, and
     * does not correct the filter with it (`RangeUpdateMode.RANGES`), so nothing is counted twice.
     *
     * Ranges to access points that are not in the plan are ignored; identifiers are compared ignoring case
     * because Android reports a BSSID in lower case.
     *
     * @param ranges ranges received, on the thread of the ranging source.
     */
    private fun onRanges(ranges: List<RttRange>) {
        val known = ranges.mapNotNull { range ->
            accessPointsByLowercaseId[range.id.lowercase()]?.let { ap ->
                range.copy(id = ap.id, stdMeters = max(range.stdMeters, MIN_RANGE_STD))
            }
        }
        if (known.isEmpty()) {
            return
        }
        val now = clockNs()
        val newestNs = known.maxOf { it.timestampNs }
        val fix = synchronized(lock) {
            rangeCount += known.size
            lastMeasurementNs = now
            for (range in known) {
                latest[range.id] = range
            }
            if (solveWifi(newestNs)) wifi else MapEstimate()
        }
        synchronized(recorderLock) {
            val writer = recorder
            if (writer != null) {
                for (range in known) {
                    record {
                        writer.writeRange(range.timestampNs, now, range.id, range.distanceMeters, range.stdMeters)
                    }
                }
            }
        }
        val e = estimator
        if (e != null && options.source == FusionSource.RANGES) {
            for (range in known) {
                val ap = accessPoints.getValue(range.id)
                e.submitRange(
                    range.timestampNs, range.distanceMeters, range.stdMeters, ap.x, ap.y, ap.z,
                    locationCovariances[range.id], sourceIds.getValue(range.id)
                )
            }
        }
        if (fix.isAvailable) {
            submitFix(e, fix, newestNs, now)
        }
    }

    /**
     * Submits the Wi-Fi only position as a position fix to the estimator, and records it, so that a replay
     * can score the Wi-Fi alone whatever the source of the run. It is called on the thread of the ranging
     * source only.
     *
     * @param e estimator of the run, or `null` to only record.
     * @param fix Wi-Fi only position, available.
     * @param timestampNs timestamp in nanoseconds of the newest range used by the fix.
     * @param now session clock time in nanoseconds of the ranges, written to the recorder.
     */
    private fun submitFix(e: FusionEstimator?, fix: MapEstimate, timestampNs: Long, now: Long) {
        fixCovariance.setElementAt(0, 0, fix.covarianceXx)
        fixCovariance.setElementAt(0, 1, fix.covarianceXy)
        fixCovariance.setElementAt(1, 0, fix.covarianceXy)
        fixCovariance.setElementAt(1, 1, fix.covarianceYy)
        e?.submitPositionFix(timestampNs, fix.x, fix.y, fixCovariance, 0)
        synchronized(recorderLock) {
            val writer = recorder ?: return
            fixRecordPosition[0] = fix.x
            fixRecordPosition[1] = fix.y
            fixRecordPosition[2] = options.deviceHeightMeters
            fixRecordCovariance.fill(0.0)
            fixRecordCovariance[0] = fix.covarianceXx
            fixRecordCovariance[1] = fix.covarianceXy
            fixRecordCovariance[3] = fix.covarianceXy
            fixRecordCovariance[4] = fix.covarianceYy
            fixRecordCovariance[8] = HEIGHT_VARIANCE
            record { writer.writeFix(timestampNs, now, 0, fixRecordPosition, fixRecordCovariance) }
        }
    }

    /**
     * Solves the Wi-Fi only position from the latest ranges, dropping those older than
     * [FusedLocationOptions.solverWindowSeconds] with respect to [newestNs]. On success [wifi] is
     * updated; on failure it keeps the last position solved, which is shown and scored while it is at most
     * [MAX_WIFI_AGE_SECONDS] old (the replay of a recording also scores the last fix). It must be called with
     * [lock] held.
     *
     * @param newestNs timestamp in nanoseconds of the range that triggered the solve.
     * @return `true` if a new position was solved.
     */
    private fun solveWifi(newestNs: Long): Boolean {
        val windowNs = (options.solverWindowSeconds * NANOS_PER_SECOND).toLong()
        latest.values.removeAll { newestNs - it.timestampNs > windowNs }
        solverRanges.clear()
        for (r in latest.values) {
            solverRanges.add(WifiRange(r.id, r.distanceMeters, max(r.stdMeters, MIN_RANGE_STD)))
        }
        if (solver.solve(solverRanges, accessPoints)) {
            wifi = MapEstimate(
                solver.x, solver.y, solver.covariance(0, 0), solver.covariance(0, 1), solver.covariance(1, 1)
            )
            wifiTimestampNs = newestNs
            return true
        }
        return false
    }

    /**
     * Counts an external measurement applied by the filter and keeps the normalised innovation squared of
     * the last range or position fix. It is called on the sensor thread by the estimator.
     *
     * @param result result of the processed measurement.
     */
    private fun onProcessed(result: ExternalMeasurementResult) {
        if (result.status == MeasurementStatus.ACCEPTED && result.updateApplied) {
            acceptedCount++
        }
        val nis = result.normalisedInnovationSquared
        if (result.kind == ExternalMeasurementKind.RANGE) {
            lastRangeInnovation = nis
        } else if (result.kind == ExternalMeasurementKind.POSITION_FIX) {
            lastFixInnovation = nis
        }
    }

    /**
     * Counts a processed pose for the output rate and publishes the state, about 10 times per second.
     *
     * @param timestampNs timestamp in nanoseconds of the processed pose.
     */
    private fun onPose(timestampNs: Long) {
        rateMeter.onSample(timestampNs)
        if (refreshLimiter.tryAcquire(timestampNs)) {
            publish()
        }
    }

    /**
     * Requests a refresh of the published state on the UI thread, coalescing bursts of requests.
     */
    private fun publish() {
        post { refresh() }
    }

    /**
     * Builds the state from the estimator and the Wi-Fi only position, stores it in [state] and hands it to
     * [stateListener]. The estimator is read under [lock]. Without an estimator the fused position, height,
     * heading and aiding are unavailable, and the health counters keep their last values.
     */
    private fun refresh() {
        val e = estimator
        val now = clockNs()
        val snapshot = synchronized(lock) {
            var fused = MapEstimate()
            var height = Double.NaN
            var heading = Double.NaN
            var sigma = Double.NaN
            var aiding = state.headingAidingState
            var health = state.health
            if (e != null) {
                if (isInMap(e)) {
                    e.getMapPosition(position)
                    height = position[2]
                    fused = MapEstimate(position[0], position[1])
                    if (e.getMapPositionCovariance(covariance)) {
                        fused = MapEstimate(position[0], position[1], covariance[0], covariance[1], covariance[4])
                    }
                }
                heading = e.getMapHeading()
                sigma = e.getMapYawStandardDeviation()
                aiding = e.headingAidingState
                health = FusionHealth(
                    acceptedCount, e.rejectedCount.toLong(), e.skippedCount.toLong(), e.staleCount, e.droppedCount
                )
            }
            val age = if (lastMeasurementNs == Long.MIN_VALUE) {
                Double.NaN
            } else {
                (now - lastMeasurementNs) / NANOS_PER_SECOND
            }
            FusedLocationUiState(
                running, if (isWifiRecent(now)) wifi else MapEstimate(), fused, height, heading, sigma, aiding, health,
                lastRangeInnovation, lastFixInnovation, age, rateMeter.rateHz, rangeCount,
                summary(CheckpointErrors.Source.WIFI), summary(CheckpointErrors.Source.FUSED),
                latest.values.count { now - it.timestampNs <= options.solverWindowSeconds * NANOS_PER_SECOND },
                recordingErrorCount
            )
        }
        state = snapshot
        stateListener?.invoke(snapshot)
    }

    /**
     * Tells whether there is a Wi-Fi only position recent enough to show and score. Called with [lock] held.
     *
     * @param now session clock time in nanoseconds.
     * @return `true` if [wifi] is at most [MAX_WIFI_AGE_SECONDS] old.
     */
    private fun isWifiRecent(now: Long): Boolean =
        wifi.isAvailable && (now - wifiTimestampNs) / NANOS_PER_SECOND <= MAX_WIFI_AGE_SECONDS

    /**
     * Tells whether the position of the estimator is a position in the map. With heading aiding it is not
     * until the alignment is found; without it the alignment is the one of the options.
     *
     * @param e estimator of the run.
     * @return `true` if the position can be shown on the map and scored.
     */
    private fun isInMap(e: FusionEstimator): Boolean =
        !options.headingAiding || e.headingAidingState != HeadingAidingState.UNALIGNED

    /**
     * Summarises the checkpoint errors of one source.
     *
     * @param s source whose errors are summarised.
     * @return number of checkpoints scored, and their horizontal RMS, 95th percentile and maximum error.
     */
    private fun summary(s: CheckpointErrors.Source) = CheckpointSummary(
        checkpointErrors.count(s), checkpointErrors.rms(s), checkpointErrors.percentile95(s),
        checkpointErrors.maximum(s)
    )

    /**
     * Clears the accumulated state: ranges, Wi-Fi only position, checkpoint errors, counters, innovations
     * and the output rate. The published state keeps only the running flag.
     */
    private fun clearState() {
        synchronized(lock) {
            latest.clear()
            wifi = MapEstimate()
            lastMeasurementNs = Long.MIN_VALUE
            rangeCount = 0L
            checkpointErrors.clear()
        }
        acceptedCount = 0L
        lastRangeInnovation = Double.NaN
        lastFixInnovation = Double.NaN
        rateMeter.reset()
        state = FusedLocationUiState(running = running)
    }

    /**
     * Runs a write to the recorder and counts it when it fails, instead of failing the run. A line that
     * cannot be written, because its timestamp does not increase ([IllegalArgumentException]) or because of
     * an I/O error ([java.io.IOException]), is skipped and counted in [recordingErrorCount].
     *
     * @param block write to the recorder.
     */
    private inline fun record(block: () -> Unit) {
        try {
            block()
        } catch (e: IllegalArgumentException) {
            recordingErrorCount++
        } catch (e: java.io.IOException) {
            recordingErrorCount++
        }
    }

    private companion object {
        /** Name of the option that records the `yDown` flag of the map frame of the plan. */
        const val Y_DOWN_OPTION = "yDown"

        /** Size of a horizontal position fix: x and y. */
        const val FIX_SIZE = 2

        /** Size of the location of an access point: x, y and height. */
        const val LOCATION_SIZE = 3

        /** Size of a position in the map frame: x, y and height. */
        const val POSITION_SIZE = 3

        /** Size of a 3x3 covariance, row major. */
        const val COVARIANCE_SIZE = 9

        /** Smallest standard deviation of a range in meters, so that no range gets an infinite weight. */
        const val MIN_RANGE_STD = 0.05

        /** Oldest Wi-Fi only position scored at a checkpoint, in seconds, as in the replay of a recording. */
        const val MAX_WIFI_AGE_SECONDS = 10.0

        /** Variance in m² of the height recorded with a fix, which has no height of its own. */
        const val HEIGHT_VARIANCE = 1e-4

        /** Nanoseconds in a second, as a double. */
        const val NANOS_PER_SECOND = 1e9
    }
}
