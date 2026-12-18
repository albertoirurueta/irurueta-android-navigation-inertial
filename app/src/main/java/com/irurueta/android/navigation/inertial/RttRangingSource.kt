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

import android.annotation.SuppressLint
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.net.wifi.ScanResult
import android.net.wifi.WifiManager
import android.net.wifi.rtt.RangingRequest
import android.net.wifi.rtt.RangingResult
import android.net.wifi.rtt.RangingResultCallback
import android.net.wifi.rtt.WifiRttManager
import android.os.Build
import android.os.SystemClock
import androidx.annotation.RequiresApi
import java.util.concurrent.Executor

/**
 * Range measured with Wi-Fi round trip time (RTT, IEEE 802.11mc/az) to an access point.
 *
 * @property id identifier of the access point: its BSSID, as reported by [WifiManager.getScanResults].
 * @property distanceMeters measured distance, in meters.
 * @property stdMeters standard deviation reported with the measurement, in meters.
 * @property timestampNs time of the measurement in nanoseconds of the `SystemClock.elapsedRealtimeNanos`
 * clock, the clock of the sensor timestamps.
 */
data class RttRange(
    val id: String,
    val distanceMeters: Double,
    val stdMeters: Double,
    val timestampNs: Long
)

/**
 * Source of Wi-Fi RTT ranges to a set of access points.
 *
 * Implementations deliver ranges on a thread of their own: listeners must be thread safe and must not
 * block.
 */
interface RttRangingSource {

    /**
     * Listener notified of the valid ranges of each ranging result, on any thread.
     */
    var listener: Listener?

    /**
     * Starts ranging. Calling it while already started has no effect.
     */
    fun start()

    /**
     * Stops ranging. Calling it when not started, or more than once, has no effect.
     */
    fun stop()

    /**
     * Listener of [RttRange] measurements.
     */
    fun interface Listener {
        /**
         * Called once per ranging result with its successful ranges. They are given together, and not one
         * by one, so that a position is solved once from all of them.
         *
         * @param ranges measured ranges, never empty.
         */
        fun onRanges(ranges: List<RttRange>)
    }
}

/**
 * Raw result of one access point in a ranging round, as delivered by an [RttRangingBackend].
 *
 * @property id BSSID of the access point.
 * @property successful true if the measurement succeeded and the distance values are valid.
 * @property distanceMm distance in millimeters (only valid if [successful]).
 * @property stdMm standard deviation of the distance in millimeters (only valid if [successful]).
 * @property timestampMillis ranging time in milliseconds of the elapsed real time clock.
 */
data class RttRawResult(
    val id: String,
    val successful: Boolean,
    val distanceMm: Int,
    val stdMm: Int,
    val timestampMillis: Long
)

/**
 * Thin layer over the platform Wi-Fi RTT API, so that [AndroidRttRangingSource] can be tested without
 * the final platform classes.
 */
interface RttRangingBackend {

    /**
     * Maximum number of access points per ranging request.
     */
    val maxPeers: Int

    /**
     * True if Wi-Fi RTT is currently available (supported, Wi-Fi on, location on).
     */
    val isAvailable: Boolean

    /**
     * Notified when [isAvailable] may have changed.
     */
    var availabilityListener: (() -> Unit)?

    /**
     * Starts one ranging request.
     *
     * @param ids BSSIDs of at most [maxPeers] access points.
     * @param executor executor where the callback is called.
     * @param callback receives the outcome.
     */
    fun startRanging(ids: List<String>, executor: Executor, callback: Callback)

    /**
     * Releases resources (broadcast receivers). Idempotent.
     */
    fun release()

    /**
     * Outcome of a ranging request.
     */
    interface Callback {
        /**
         * Called with the results of the requested access points.
         *
         * @param results results, successful or not.
         */
        fun onResults(results: List<RttRawResult>)

        /**
         * Called when the whole request failed.
         *
         * @param code platform error code.
         */
        fun onFailure(code: Int)
    }
}

/**
 * Ranging source over [RttRangingBackend] (the platform [WifiRttManager] in [AndroidWifiRttBackend]).
 *
 * **Operation.** While started and RTT is available, the access points are split into chunks of at
 * most [RttRangingBackend.maxPeers]; the chunks are requested one after the other (a new request is not
 * made until the previous one has answered, as the platform throttles overlapping requests) and when the
 * last one answers a new round starts. Failed results are dropped and counted in [failedCount]; whole
 * request failures are counted in [errorCount]. After a failure, or a result without any valid range (for
 * example when no access point of the plan is in the Wi-Fi scan), the next request is made through
 * [scheduleRetry], not at once, to avoid a busy loop against the platform throttling.
 *
 * **Time.** The platform timestamp is in milliseconds of the elapsed real time clock; it is converted to
 * nanoseconds of the same clock, the one used by the sensors.
 *
 * **Threading.** Results arrive on [executor]. State changes are synchronized.
 *
 * @property backend platform layer.
 * @property accessPointIds BSSIDs of the access points to range to.
 * @property executor executor of the platform callbacks.
 * @property scheduleRetry runs the given task after a delay. It must not run it synchronously.
 */
class AndroidRttRangingSource(
    private val backend: RttRangingBackend,
    private val accessPointIds: List<String>,
    private val executor: Executor,
    private val scheduleRetry: (task: () -> Unit) -> Unit
) : RttRangingSource {

    /** Guards the state below, shared by the caller and the callbacks of the platform. */
    private val lock = Any()

    /** Whether the source is started. */
    private var started = false

    /** Whether a request has been made and has not answered yet. */
    private var requestInFlight = false

    /** Index of the chunk of access points of the next request. */
    private var nextChunk = 0

    /** Incremented on every start and stop, so that answers to older requests are ignored. */
    private var generation = 0

    /** Value of [rangeCount]. */
    private var validCount = 0L

    /** Value of [failedCount]. */
    private var failed = 0L

    /** Value of [errorCount]. */
    private var errors = 0L

    /** Value of [roundCount]. */
    private var rounds = 0L

    /**
     * Listener notified of the valid ranges of each result.
     */
    @Volatile
    override var listener: RttRangingSource.Listener? = null

    /**
     * Number of valid ranges delivered.
     */
    val rangeCount: Long
        get() = synchronized(lock) { validCount }

    /**
     * Number of results dropped because the measurement failed.
     */
    val failedCount: Long
        get() = synchronized(lock) { failed }

    /**
     * Number of whole requests that failed.
     */
    val errorCount: Long
        get() = synchronized(lock) { errors }

    /**
     * Number of ranging rounds completed (all chunks answered).
     */
    val roundCount: Long
        get() = synchronized(lock) { rounds }

    /**
     * True if started.
     */
    val isStarted: Boolean
        get() = synchronized(lock) { started }

    override fun start() {
        synchronized(lock) {
            if (started) return
            started = true
            generation++
            nextChunk = 0
            requestInFlight = false
        }
        backend.availabilityListener = { onAvailabilityChanged() }
        requestNext()
    }

    override fun stop() {
        synchronized(lock) {
            if (!started) return
            started = false
            generation++
            requestInFlight = false
        }
        backend.availabilityListener = null
    }

    /** Resumes ranging when RTT becomes available. */
    private fun onAvailabilityChanged() {
        requestNext()
    }

    /**
     * Requests the next chunk of access points, starting a new round after the last one. Does nothing when
     * stopped, when RTT is not available or while a request is in flight.
     */
    private fun requestNext() {
        val ids: List<String>
        val gen: Int
        synchronized(lock) {
            if (!started || requestInFlight || accessPointIds.isEmpty() || !backend.isAvailable) {
                return
            }
            val size = maxOf(1, backend.maxPeers)
            val from = nextChunk * size
            if (from >= accessPointIds.size) {
                nextChunk = 0
            }
            val start = nextChunk * size
            ids = accessPointIds.subList(start, minOf(start + size, accessPointIds.size))
            nextChunk++
            requestInFlight = true
            gen = generation
        }
        try {
            backend.startRanging(ids, executor, object : RttRangingBackend.Callback {
                override fun onResults(results: List<RttRawResult>) {
                    handleResults(gen, results)
                }

                override fun onFailure(code: Int) {
                    handleFailure(gen)
                }
            })
        } catch (e: SecurityException) {
            handleFailure(gen)
        }
    }

    /**
     * Delivers the valid ranges of a request and makes the next one, at once or, without any valid range,
     * later.
     *
     * @param gen generation of the request; the results of an older one are ignored.
     * @param results results of the access points requested.
     */
    private fun handleResults(gen: Int, results: List<RttRawResult>) {
        val toNotify = ArrayList<RttRange>(results.size)
        synchronized(lock) {
            if (gen != generation) return
            requestInFlight = false
            for (r in results) {
                if (r.successful) {
                    validCount++
                    toNotify.add(
                        RttRange(
                            r.id,
                            r.distanceMm / MM_PER_METER,
                            r.stdMm / MM_PER_METER,
                            r.timestampMillis * NS_PER_MS
                        )
                    )
                } else {
                    failed++
                }
            }
            if (nextChunk * maxOf(1, backend.maxPeers) >= accessPointIds.size) {
                rounds++
            }
        }
        if (toNotify.isEmpty()) {
            retryLater(gen)
        } else {
            listener?.onRanges(toNotify)
            requestNext()
        }
    }

    /**
     * Counts a request that failed as a whole and retries later.
     *
     * @param gen generation of the request; the failure of an older one is ignored.
     */
    private fun handleFailure(gen: Int) {
        synchronized(lock) {
            if (gen != generation) return
            requestInFlight = false
            errors++
        }
        retryLater(gen)
    }

    /**
     * Makes the next request after the delay of [scheduleRetry], unless the source was stopped or
     * restarted meanwhile. If a request was already made (availability change) it does nothing.
     *
     * @param gen generation of the request that gave no range.
     */
    private fun retryLater(gen: Int) {
        scheduleRetry {
            if (synchronized(lock) { gen == generation }) {
                requestNext()
            }
        }
    }

    private companion object {
        /** Millimeters in a meter. */
        const val MM_PER_METER = 1000.0
        /** Nanoseconds in a millisecond. */
        const val NS_PER_MS = 1_000_000L
    }
}

/**
 * [RttRangingBackend] over the platform [WifiRttManager].
 *
 * Access points are resolved to [ScanResult] through the latest scan of the [WifiManager]; an access
 * point that is not in the scan is reported as a failed result. It does not ask for scans: a
 * [WifiAccessPointScanner] has to keep them fresh. Availability changes are received with
 * [WifiRttManager.ACTION_WIFI_RTT_STATE_CHANGED].
 *
 * @property context context used to register the availability receiver.
 * @property rttManager platform manager, or null if the device has no Wi-Fi RTT.
 * @property wifiManager platform Wi-Fi manager used to resolve the scan results.
 * Requires Android 9 (API 28), the first with Wi-Fi RTT.
 */
@RequiresApi(Build.VERSION_CODES.P)
class AndroidWifiRttBackend(
    private val context: Context,
    private val rttManager: WifiRttManager?,
    private val wifiManager: WifiManager?
) : RttRangingBackend {

    /** Receiver of the availability changes, or `null` while not registered. */
    private var receiver: BroadcastReceiver? = null

    override val maxPeers: Int
        get() = RangingRequest.getMaxPeers()

    override val isAvailable: Boolean
        get() = rttManager?.isAvailable == true

    override var availabilityListener: (() -> Unit)? = null
        set(value) {
            field = value
            if (value != null) register() else unregister()
        }

    @SuppressLint("MissingPermission")
    override fun startRanging(ids: List<String>, executor: Executor, callback: RttRangingBackend.Callback) {
        val manager = rttManager
        if (manager == null) {
            callback.onFailure(RangingResultCallback.STATUS_CODE_FAIL)
            return
        }
        @Suppress("DEPRECATION")
        val scan = wifiManager?.scanResults.orEmpty()
        val found = ids.mapNotNull { id -> scan.firstOrNull { it.BSSID.equals(id, true) } }
        val missing = ids.filter { id -> found.none { it.BSSID.equals(id, true) } }
        if (found.isEmpty()) {
            callback.onResults(missing.map { RttRawResult(it, false, 0, 0, 0L) })
            return
        }
        val request = RangingRequest.Builder().addAccessPoints(found).build()
        manager.startRanging(request, executor, object : RangingResultCallback() {
            override fun onRangingFailure(code: Int) {
                callback.onFailure(code)
            }

            override fun onRangingResults(results: MutableList<RangingResult>) {
                val raw = results.map { toRawResult(it) } + missing.map { RttRawResult(it, false, 0, 0, 0L) }
                callback.onResults(raw)
            }
        })
    }

    override fun release() {
        unregister()
    }

    /** Registers the receiver of availability changes, if it is not registered. */
    private fun register() {
        if (receiver != null) return
        val r = object : BroadcastReceiver() {
            override fun onReceive(context: Context?, intent: Intent?) {
                availabilityListener?.invoke()
            }
        }
        receiver = r
        context.registerReceiver(r, IntentFilter(WifiRttManager.ACTION_WIFI_RTT_STATE_CHANGED))
    }

    /** Unregisters the receiver of availability changes, if it is registered. */
    private fun unregister() {
        val r = receiver ?: return
        receiver = null
        try {
            context.unregisterReceiver(r)
        } catch (ignored: IllegalArgumentException) {
            // already unregistered
        }
    }

    companion object {
        /**
         * Creates a backend for the given context, with the system services it needs.
         *
         * @param context any context.
         * @return the backend (unavailable if the device has no Wi-Fi RTT).
         */
        fun create(context: Context): AndroidWifiRttBackend {
            val app = context.applicationContext
            return AndroidWifiRttBackend(
                app,
                app.getSystemService(WifiRttManager::class.java),
                app.getSystemService(WifiManager::class.java)
            )
        }

        /**
         * Converts a platform result. The measured values of a failed one, its timestamp included, must not
         * be read: the platform throws an [IllegalStateException].
         *
         * A result can also be empty although its status is successful: no measurement of the burst
         * succeeded, and the distance and its deviation are exactly zero (seen on a Pixel 7a with access
         * points that are far). It is converted to a failed one; taken as a range, it would be the most precise.
         *
         * @param result platform result.
         * @return the converted result.
         */
        fun toRawResult(result: RangingResult): RttRawResult {
            val id = result.macAddress?.toString().orEmpty()
            return if (result.status == RangingResult.STATUS_SUCCESS && !isEmpty(result)) {
                RttRawResult(id, true, result.distanceMm, result.distanceStdDevMm, result.rangingTimestampMillis)
            } else {
                RttRawResult(id, false, 0, 0, 0L)
            }
        }

        /**
         * Tells whether a successful result has no measurement.
         *
         * @param result successful platform result.
         * @return `true` if it must not be used.
         */
        private fun isEmpty(result: RangingResult): Boolean = result.numSuccessfulMeasurements <= 0 ||
            (result.distanceMm == 0 && result.distanceStdDevMm == 0)

        /**
         * Current elapsed real time in nanoseconds, the clock of [RttRange.timestampNs].
         *
         * @return elapsed real time in nanoseconds.
         */
        fun nowNs(): Long = SystemClock.elapsedRealtimeNanos()
    }
}
