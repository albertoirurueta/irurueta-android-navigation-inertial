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

package com.irurueta.android.navigation.inertial.collectors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.SystemClock
import android.os.SystemClock.elapsedRealtimeNanos
import com.irurueta.android.navigation.inertial.collectors.interpolators.SensorMeasurementInterpolator
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SyncedSensorMeasurement
import java.util.ArrayDeque
import java.util.Deque
import java.util.Queue

/**
 * Base class for synced sensor collectors.
 * This collector temporarily buffers measurements from multiple sensors in order to perform
 * synchronization.
 * Synchronized measurement values are by default interpolated.
 *
 * Synchronization works as follows:
 * - Each sensor has its own queue of samples ordered by timestamp, which keeps the samples within
 * the last [windowNanoseconds] with respect to the newest event of any sensor. Trimming never
 * empties a queue: the newest sample of each sensor, and the newest one at or before the start of
 * the window, are always kept, so a slow or stalled sensor results in an increasing (and visible)
 * sample age instead of dropped data.
 * - A synced measurement is built for a target timestamp, which is the timestamp of each sample of
 * the primary sensor, by interpolating (or picking the closest of) the samples of every sensor.
 * [SyncedSensorMeasurement.sampleAgeNanoseconds] tells how old each used sample is.
 * - [syncPolicy] defines when a synced measurement is emitted. With [SyncPolicy.HOLD_LAST]
 * (default) it is emitted as soon as a primary sample arrives, holding the latest sample of
 * the other sensors if no later one is available. With [SyncPolicy.DELAY_AND_INTERPOLATE] it is
 * delayed until every other sensor has a sample at or after the target timestamp, at most
 * [maxEmissionDelayNanoseconds] (measured with sensor timestamps), after which it is emitted
 * with held samples. Nothing is emitted until every sensor has delivered its first sample:
 * primary samples received before that are dropped. From then on a primary sample is never
 * dropped, except a late, out of order event that is older than the window and older than the
 * newest sample held for its sensor (counted in [numberOfDiscardedMeasurements]).
 * - A sensor whose newest sample is older than [stalledSensorTimeoutNanoseconds] when any other
 * sensor delivers is reported through [stalledSensorListener] (transitions only). Because
 * detection is driven by the events of the other sensors, it cannot fire if every sensor stops.
 *
 * Sensor events are processed on a dedicated background thread owned by the collector, created by
 * [start] and terminated by [stop]. By default listeners are notified on that thread, while the
 * internal lock is held, with a measurement instance that is reused between calls. Set
 * [listenerHandler] to be notified on another thread (e.g. the main thread), in which case a copy
 * of the measurement is posted for each notification. Events still being delivered when [stop]
 * is called, or that belong to a previous run, are ignored, so no listener is notified once
 * [stop] has returned (unless a notification was already posted to [listenerHandler]).
 *
 * @property context Android context.
 * @property windowNanoseconds amount of time to keep measurements buffered expressed in nanoseconds.
 * @property interpolationEnabled indicates whether measurements interpolation is enabled or not.
 * @property measurementListener listener to notify new measurements.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 *
 * @param M type of synchronized measurement.
 * @param C type of synchronized collector.
 * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
 * documentation site.
 */
abstract class SyncedSensorCollector<M : SyncedSensorMeasurement<M>, C : SyncedSensorCollector<M, C>>(
    val context: Context,
    val windowNanoseconds: Long = DEFAULT_WINDOW_NANOSECONDS,
    val interpolationEnabled: Boolean = true,
    var measurementListener: OnMeasurementListener<M, C>? = null,
    var accuracyChangedListener: OnAccuracyChangedListener<M, C>? = null
) {
    /**
     * Buffer of measurements being kept for a specified window of time to allow measurement
     * synchronization. It contains one queue ordered by timestamp per sensor type, created when
     * [start] is called. It must only be accessed from [processSyncedSample].
     */
    protected val buffer: MutableMap<Int, Queue<SensorMeasurement<*>>> = HashMap()

    /**
     * Buffer state of each sensor type, including free instances to be recycled.
     */
    private val sensorStates = ArrayList<SensorState>()

    /**
     * Preallocated ring of timestamps of primary samples waiting to be emitted when using
     * [SyncPolicy.DELAY_AND_INTERPOLATE].
     */
    private val pendingTimestamps = LongArray(PENDING_CAPACITY)

    /**
     * Index of the oldest pending timestamp within [pendingTimestamps].
     */
    private var pendingHead = 0

    /**
     * Number of pending timestamps.
     */
    private var pendingCount = 0

    /**
     * Temporary storage used to insert out of order samples.
     */
    private val scratch = ArrayList<SensorMeasurement<*>>()

    /**
     * Timestamp of the first accepted event since started, or [NO_TIMESTAMP].
     */
    private var firstTimestamp = NO_TIMESTAMP

    /**
     * Owns the thread where sensor events are delivered.
     */
    private val callbackThread = SensorCallbackThread(javaClass.simpleName)

    /**
     * Guards the buffer, pending timestamps, stall flags and start/stop transitions.
     */
    private val lock = Any()

    /**
     * Indicates whether sensor events are accepted. It becomes false when [stop] is called and
     * true again when [start] is called, so events still in flight after [stop] are ignored.
     */
    private var acceptingEvents = true

    /**
     * Internal listener to handle sensor events.
     */
    private val sensorEventListener = object : SensorEventListener {

        override fun onSensorChanged(event: SensorEvent?) {
            if (event == null) {
                return
            }

            synchronized(lock) {
                // ignore events still in flight after stop, or from the thread of a previous run
                if (!acceptingEvents || callbackThread.isCurrentThreadStale()) {
                    return
                }
                processSensorEvent(event)
            }
        }

        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
            processAccuracyChanged(sensor, accuracy)
        }
    }

    /**
     * System sensor manager.
     */
    protected val sensorManager: SensorManager? by lazy {
        context.getSystemService(Context.SENSOR_SERVICE) as SensorManager?
    }

    /**
     * Indicates the sensor type of the primary sensor being used for measurements synchronization.
     */
    protected abstract val primarySensorType: Int

    /**
     * Instance of measurement being reused and notified after conversion of sensor events.
     */
    protected abstract val measurement: M

    /**
     * Sensors being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensors.
     * @see sensorsAvailable
     */
    abstract val sensors: Collection<Sensor>?

    /**
     * Indicates whether requested sensors are available or not.
     */
    abstract val sensorsAvailable: Boolean

    /**
     * Policy used to decide when synced measurements are emitted. It cannot be changed while
     * running.
     *
     * @throws IllegalStateException if set while running.
     */
    var syncPolicy: SyncPolicy = SyncPolicy.HOLD_LAST
        set(value) {
            check(!running) { "Sync policy cannot be changed while running" }
            field = value
        }

    /**
     * Maximum time, expressed in nanoseconds of sensor timestamps, that a primary sample is
     * delayed waiting for other sensors when [syncPolicy] is [SyncPolicy.DELAY_AND_INTERPOLATE].
     * It is equal to [windowNanoseconds] by default, which is also its maximum: samples older
     * than the window are not buffered, so a primary sample cannot be delayed any longer. It
     * cannot be changed while running.
     *
     * @throws IllegalStateException if set while running.
     * @throws IllegalArgumentException if set to a negative value or to a value greater than
     * [windowNanoseconds].
     */
    var maxEmissionDelayNanoseconds: Long = windowNanoseconds
        set(value) {
            check(!running) { "Maximum emission delay cannot be changed while running" }
            require(value >= 0L) { "Maximum emission delay must not be negative" }
            require(value <= windowNanoseconds) {
                "Maximum emission delay must not exceed the buffered window"
            }
            field = value
        }

    /**
     * A sensor is considered stalled when its newest sample is older than this timeout,
     * expressed in nanoseconds, at the moment any other sensor delivers a sample. A sensor that
     * has not delivered any sample yet is stalled when the timeout elapsed since the first event
     * received. By default it is 1 second.
     */
    @Volatile
    var stalledSensorTimeoutNanoseconds: Long = DEFAULT_STALLED_SENSOR_TIMEOUT_NANOSECONDS

    /**
     * Listener notified when a sensor becomes stalled or recovers.
     * Notifications only happen on transitions. Detection is evaluated when other sensors
     * deliver samples, so it cannot fire if every sensor stops delivering.
     */
    @Volatile
    var stalledSensorListener: OnSensorStalledListener<M, C>? = null

    /**
     * Handler where listeners are notified, or null (default) to notify directly on the collector
     * thread.
     * When set, a copy of the measurement is posted for every notification (which allocates), so
     * the notified instance is never rewritten by the collector thread while it is being read.
     * When null, the notified measurement is reused between consecutive notifications and must
     * not be retained nor accessed from other threads.
     * It applies to measurement, stalled sensor and accuracy notifications.
     */
    @Volatile
    var listenerHandler: Handler? = null

    /**
     * Timestamp when collector started expressed as a monotonically increasing timestamp in
     * nanoseconds as indicated by [SystemClock.elapsedRealtimeNanos].
     * It is informational: it is not used to discard events.
     */
    var startTimestamp = 0L
        private set

    /**
     * Indicates whether collector is running and collecting measurements.
     */
    @Volatile
    var running = false
        private set

    /**
     * Gets number of synced measurements emitted since this collector started.
     */
    @Volatile
    var numberOfProcessedMeasurements: Long = 0
        private set

    /**
     * Gets number of events discarded since this collector started because they were older than
     * the buffered window and also older than the newest sample held for their sensor.
     */
    @Volatile
    var numberOfDiscardedMeasurements: Long = 0
        private set

    /**
     * Gets most recent timestamp of all measurements accepted so far.
     * Timestamp is expressed in nanoseconds by a monotonic clock based on
     * [SystemClock.elapsedRealtimeNanos].
     */
    @Volatile
    var mostRecentTimestamp: Long = 0L
        private set

    /**
     * Starts collecting sensor measurements.
     * Nothing is done if this collector is already running. The buffer is cleared. If any sensor
     * cannot be registered, sensors already registered are unregistered, and this collector is
     * left not running.
     *
     * @param startTimestamp monotonically increasing timestamp when collector starts. If not
     * provided, system clock is used by default, otherwise, the value can be provided to sync
     * multiple sensor collector instances. It is informational and not used to discard events.
     * @return true if sensors are available and were successfully enabled, false if sensors could
     * not be started or are already running.
     */
    fun start(startTimestamp: Long = elapsedRealtimeNanos()): Boolean {
        val registered = synchronized(lock) {
            if (running) return false

            val sensors = this.sensors ?: return false
            val sensorManager = this.sensorManager ?: return false
            this.startTimestamp = startTimestamp

            resetState()
            for (sensor in sensors) {
                stateFor(sensor.type)
            }

            acceptingEvents = true
            callbackThread.start()
            val handler = callbackThread.handler
            var registered = true
            for (sensor in sensors) {
                val sensorRegistered = sensorManager.registerListener(
                    sensorEventListener,
                    sensor,
                    getSensorDelayFor(sensor),
                    handler
                )
                registered = registered && sensorRegistered
            }

            if (!registered) {
                // unregister everything that might have been registered
                for (sensor in sensors) {
                    sensorManager.unregisterListener(sensorEventListener, sensor)
                }
                acceptingEvents = false
                resetState()
            }
            running = registered
            registered
        }
        if (!registered) {
            // outside the lock, so that an event being delivered cannot delay termination
            callbackThread.stop()
        }
        return registered
    }

    /**
     * Stops collecting sensor measurements.
     * Sensors are always unregistered, the buffer, pending samples, sample ages and stalled flags
     * are cleared, counters are reset and the callback thread is terminated, so this method can
     * be safely called several times. Events still being delivered are ignored afterwards.
     * The callback thread is terminated without holding the internal lock, so an event being
     * delivered at that moment cannot make this method wait.
     */
    fun stop() {
        synchronized(lock) {
            val sensors = this.sensors
            if (sensors != null) {
                for (sensor in sensors) {
                    sensorManager?.unregisterListener(sensorEventListener, sensor)
                }
            } else {
                sensorManager?.unregisterListener(sensorEventListener)
            }

            acceptingEvents = false
            resetState()
            running = false
        }
        callbackThread.stop()
    }

    /**
     * Gets sensor delay for provided sensor.
     *
     * @param sensor sensor to get delay for.
     * @return sensor delay as an integer value.
     */
    protected abstract fun getSensorDelayFor(sensor: Sensor): Int

    /**
     * Creates a new empty measurement for provided sensor type. It is called only when there is
     * no free instance to recycle, and created instances are reused afterwards, so event
     * processing does not allocate once the buffers are warm.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) of the sensor to create a
     * measurement for.
     * @return a new measurement, or null if the sensor type is not supported by this collector.
     */
    protected abstract fun newSensorMeasurement(sensorType: Int): SensorMeasurement<*>?

    /**
     * Updates provided measurement, which was created by [newSensorMeasurement] or recycled, with
     * the data of provided event, normally using the event converters of the sensor.
     *
     * @param event event containing data to update measurement.
     * @param measurement measurement to be updated.
     * @return true if measurement was updated, false if event is not supported.
     */
    protected abstract fun updateSensorMeasurement(
        event: SensorEvent,
        measurement: SensorMeasurement<*>
    ): Boolean

    /**
     * Performs interpolation of buffered measurements at a given timestamp when measurement from
     * primary sensor arrives (or, when using [SyncPolicy.DELAY_AND_INTERPOLATE], when it is due).
     * Implementations should obtain the samples of each sensor with [bufferedSamples] and call
     * [syncSample] for every sensor (without short-circuiting, so ages of all sensors are
     * updated).
     *
     * @param nowNanoSeconds timestamp expressed in nanoseconds of the primary sensor sample being
     * synchronized.
     * @return true if [measurement] was updated and must be notified, false otherwise (e.g. there
     * is no data for some sensor yet).
     */
    protected abstract fun processSyncedSample(nowNanoSeconds: Long): Boolean

    /**
     * Gets the sample of a sensor for provided target timestamp, storing the age of the used
     * sample in [measurement].
     * It interpolates (or picks the closest sample if [interpolationEnabled] is false) and does
     * not allocate.
     *
     * @param sensorType sensor type whose age is stored.
     * @param queue buffered samples of the sensor.
     * @param interpolator interpolator for the sensor.
     * @param targetNanoseconds target timestamp expressed in nanoseconds.
     * @param result instance where the sample is stored.
     * @param T type of sensor measurement.
     * @return true if there was data to obtain the sample, false if the queue was empty.
     */
    protected fun <T : SensorMeasurement<T>> syncSample(
        sensorType: SensorType,
        queue: Collection<T>,
        interpolator: SensorMeasurementInterpolator<T>,
        targetNanoseconds: Long,
        result: T
    ): Boolean {
        val age = if (interpolationEnabled) {
            interpolator.interpolateWithAge(queue, targetNanoseconds, result)
        } else {
            interpolator.findClosestWithAge(queue, targetNanoseconds, result)
        }
        measurement.setSampleAgeNanoseconds(sensorType, age)
        return age != SyncedSensorMeasurement.AGE_NOT_AVAILABLE
    }

    /**
     * Gets the buffered samples of a sensor, ordered by timestamp, with their concrete type.
     * It is meant to be used by [processSyncedSample] implementations, which know the concrete
     * type of the measurements created by [newSensorMeasurement] for each sensor type.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) whose samples are requested.
     * @param T concrete type of the measurements of the sensor.
     * @return buffered samples of the sensor, or null if the sensor has no buffer (e.g. collector
     * not started or sensor type not used by this collector).
     */
    @Suppress("UNCHECKED_CAST")
    protected fun <T : SensorMeasurement<T>> bufferedSamples(sensorType: Int): Collection<T>? {
        return buffer[sensorType] as Collection<T>?
    }

    /**
     * Processes accuracy changed event for proper notification.
     *
     * @param sensor sensor whose accuracy has changed.
     * @param accuracy new accuracy.
     */
    private fun processAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        if (sensor == null) {
            return
        }

        val sensorAccuracy = SensorAccuracy.from(accuracy) ?: return
        val sensorType = SensorType.from(sensor.type) ?: return
        val listener = accuracyChangedListener ?: return
        @Suppress("UNCHECKED_CAST")
        val collector = this as C
        val handler = listenerHandler
        if (handler == null) {
            listener.onAccuracyChanged(collector, sensorType, sensorAccuracy)
        } else {
            SensorCallbackThread.post(handler) {
                Runnable { listener.onAccuracyChanged(collector, sensorType, sensorAccuracy) }
            }
        }
    }

    /**
     * Processes a sensor event. Must be called holding [lock].
     *
     * @param event sensor event to process.
     */
    private fun processSensorEvent(event: SensorEvent) {
        val sensorType = event.sensor.type
        val state = findState(sensorType)

        // if no sensor measurement is created, it means that event is unsupported and we
        // should stop here
        val sensorMeasurement = state?.free?.pollLast()
            ?: newSensorMeasurement(sensorType)
            ?: return
        if (!updateSensorMeasurement(event, sensorMeasurement)) {
            state?.free?.addLast(sensorMeasurement)
            return
        }

        val currentState = state ?: stateFor(sensorType)
        val timestamp = sensorMeasurement.timestamp
        val queue = queueOf(currentState)

        // discard events older than the window only when the sensor already holds newer data.
        // A late sample that is newer than everything held for its sensor is kept, otherwise a
        // sensor delivering more than one window behind the others would be ignored forever
        val newest = queue.peekLast()
        if (newest != null && timestamp < newest.timestamp &&
            timestamp < mostRecentTimestamp - windowNanoseconds
        ) {
            numberOfDiscardedMeasurements += 1
            currentState.free.addLast(sensorMeasurement)
            return
        }

        insertOrdered(queue, sensorMeasurement)
        if (timestamp > currentState.newestTimestamp) {
            currentState.newestTimestamp = timestamp
        }
        if (firstTimestamp == NO_TIMESTAMP) {
            firstTimestamp = timestamp
        }
        if (timestamp > mostRecentTimestamp) {
            mostRecentTimestamp = timestamp
        }
        val now = mostRecentTimestamp

        // sensor delivered, so it is not stalled anymore
        if (currentState.stalled) {
            currentState.stalled = false
            notifyStalled(currentState.type, false)
        }

        // keep buffers short (e.g. 200ms of data)
        trimBuffer(now)

        evaluateStalledSensors(sensorType, now)

        // Try to synchronize when primary sensor sample arrives (e.g. Gyroscope)
        if (sensorType == primarySensorType) {
            if (syncPolicy == SyncPolicy.HOLD_LAST) {
                emit(timestamp)
            } else {
                addPending(timestamp)
            }
        }
        if (syncPolicy == SyncPolicy.DELAY_AND_INTERPOLATE) {
            flushPending(now)
        }
    }

    /**
     * Builds and notifies a synced measurement at provided timestamp.
     *
     * @param timestampNanoseconds timestamp expressed in nanoseconds of the primary sample used as
     * target of the synced measurement.
     */
    private fun emit(timestampNanoseconds: Long) {
        if (processSyncedSample(timestampNanoseconds)) {
            numberOfProcessedMeasurements += 1
            notifyMeasurement()
        }
    }

    /**
     * Notifies current measurement, directly or posting a copy to [listenerHandler].
     */
    @Suppress("UNCHECKED_CAST")
    private fun notifyMeasurement() {
        val listener = measurementListener ?: return
        val collector = this as C
        val handler = listenerHandler
        if (handler == null) {
            listener.onMeasurement(collector, measurement)
        } else {
            SensorCallbackThread.post(handler) {
                val copy = measurement.copy()
                Runnable { listener.onMeasurement(collector, copy) }
            }
        }
    }

    /**
     * Notifies a stalled sensor transition.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) whose state changed.
     * @param stalled true if the sensor is now stalled, false if it recovered.
     */
    @Suppress("UNCHECKED_CAST")
    private fun notifyStalled(sensorType: Int, stalled: Boolean) {
        val listener = stalledSensorListener ?: return
        val type = SensorType.from(sensorType) ?: return
        val collector = this as C
        val handler = listenerHandler
        if (handler == null) {
            listener.onSensorStalledChanged(collector, type, stalled)
        } else {
            SensorCallbackThread.post(handler) {
                Runnable { listener.onSensorStalledChanged(collector, type, stalled) }
            }
        }
    }

    /**
     * Checks every sensor other than the one that just delivered, notifying transitions to
     * stalled.
     *
     * @param deliveringSensorType sensor type (as in [Sensor.getType]) that just delivered a sample.
     * @param now most recent timestamp of all accepted measurements, expressed in nanoseconds.
     */
    private fun evaluateStalledSensors(deliveringSensorType: Int, now: Long) {
        val timeout = stalledSensorTimeoutNanoseconds
        for (i in sensorStates.indices) {
            val state = sensorStates[i]
            if (state.type == deliveringSensorType || state.stalled) {
                continue
            }
            val reference = if (state.newestTimestamp == NO_TIMESTAMP) {
                firstTimestamp
            } else {
                state.newestTimestamp
            }
            if (now - reference > timeout) {
                state.stalled = true
                notifyStalled(state.type, true)
            }
        }
    }

    /**
     * Adds a primary timestamp to the ring of pending timestamps, keeping them ordered. If the
     * ring is full, the oldest one is emitted to make room.
     *
     * @param timestampNanoseconds primary sample timestamp expressed in nanoseconds.
     */
    private fun addPending(timestampNanoseconds: Long) {
        if (pendingCount == PENDING_CAPACITY) {
            val oldest = pendingTimestamps[pendingHead]
            pendingHead = (pendingHead + 1) % PENDING_CAPACITY
            pendingCount--
            emit(oldest)
        }

        // find insertion position (normally at the end, unless events are out of order)
        var position = pendingCount
        while (position > 0 &&
            pendingTimestamps[(pendingHead + position - 1) % PENDING_CAPACITY] > timestampNanoseconds
        ) {
            position--
        }
        for (i in pendingCount downTo position + 1) {
            pendingTimestamps[(pendingHead + i) % PENDING_CAPACITY] =
                pendingTimestamps[(pendingHead + i - 1) % PENDING_CAPACITY]
        }
        pendingTimestamps[(pendingHead + position) % PENDING_CAPACITY] = timestampNanoseconds
        pendingCount++
    }

    /**
     * Emits, in order, every pending timestamp for which all other sensors have a sample at or
     * after it, or whose wait exceeded [maxEmissionDelayNanoseconds].
     *
     * @param now most recent timestamp of all accepted measurements, expressed in nanoseconds.
     */
    private fun flushPending(now: Long) {
        while (pendingCount > 0) {
            val timestamp = pendingTimestamps[pendingHead]
            if (!isReady(timestamp, now)) {
                return
            }
            pendingHead = (pendingHead + 1) % PENDING_CAPACITY
            pendingCount--
            emit(timestamp)
        }
    }

    /**
     * Indicates whether a pending timestamp can be emitted.
     *
     * @param timestamp pending primary sample timestamp expressed in nanoseconds.
     * @param now most recent timestamp of all accepted measurements, expressed in nanoseconds.
     * @return true if the timestamp is due or every other sensor has a sample at or after it,
     * false otherwise.
     */
    private fun isReady(timestamp: Long, now: Long): Boolean {
        if (now - timestamp >= maxEmissionDelayNanoseconds) {
            return true
        }
        val primary = primarySensorType
        for (i in sensorStates.indices) {
            val state = sensorStates[i]
            if (state.type != primary && state.newestTimestamp < timestamp) {
                return false
            }
        }
        return true
    }

    /**
     * Inserts a measurement into a queue keeping timestamp order.
     *
     * @param queue queue of buffered measurements of a sensor.
     * @param value measurement to insert.
     */
    private fun insertOrdered(queue: Deque<SensorMeasurement<*>>, value: SensorMeasurement<*>) {
        val last = queue.peekLast()
        if (last == null || last.timestamp <= value.timestamp) {
            queue.addLast(value)
            return
        }
        // out of order (rare): temporarily remove newer samples
        scratch.clear()
        while (queue.isNotEmpty() && queue.peekLast().timestamp > value.timestamp) {
            scratch.add(queue.pollLast())
        }
        queue.addLast(value)
        for (i in scratch.indices.reversed()) {
            queue.addLast(scratch[i])
        }
        scratch.clear()
    }

    /**
     * Removes measurements older than configured window from buffer, recycling their instances.
     * The newest sample of each sensor and the newest one at or before the window start are
     * always kept, so queues never become empty.
     *
     * @param nowNanoSeconds timestamp expressed in nanoseconds from last received measurement.
     */
    private fun trimBuffer(nowNanoSeconds: Long) {
        val windowStart = nowNanoSeconds - windowNanoseconds
        for (i in sensorStates.indices) {
            val state = sensorStates[i]
            val queue = queueOf(state)
            while (queue.size > 1) {
                val first = queue.pollFirst()
                val next = queue.peekFirst()
                if (next.timestamp <= windowStart) {
                    state.free.addLast(first)
                } else {
                    queue.addFirst(first)
                    break
                }
            }
        }
    }

    /**
     * Gets existing state of a sensor type, or null.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) to look up.
     * @return state of the sensor type, or null if it does not exist.
     */
    private fun findState(sensorType: Int): SensorState? {
        for (i in sensorStates.indices) {
            val state = sensorStates[i]
            if (state.type == sensorType) {
                return state
            }
        }
        return null
    }

    /**
     * Gets or creates the state of a sensor type.
     *
     * @param sensorType sensor type (as in [Sensor.getType]) to look up or create.
     * @return state of the sensor type.
     */
    private fun stateFor(sensorType: Int): SensorState {
        var state = findState(sensorType)
        if (state == null) {
            state = SensorState(sensorType)
            sensorStates.add(state)
            queueOf(state)
        }
        return state
    }

    /**
     * Gets the queue of a sensor from [buffer], creating it if needed.
     *
     * @param state buffered state of the sensor.
     * @return queue of buffered measurements of the sensor.
     */
    @Suppress("UNCHECKED_CAST")
    private fun queueOf(state: SensorState): Deque<SensorMeasurement<*>> {
        var queue = buffer[state.type] as Deque<SensorMeasurement<*>>?
        if (queue == null) {
            queue = ArrayDeque()
            buffer[state.type] = queue
        }
        return queue
    }

    /**
     * Clears buffer, pending timestamps, ages, stalled flags and counters. Buffered instances are
     * kept for recycling.
     */
    private fun resetState() {
        for (i in sensorStates.indices) {
            val state = sensorStates[i]
            val queue = queueOf(state)
            while (queue.isNotEmpty()) {
                state.free.addLast(queue.pollLast())
            }
            state.newestTimestamp = NO_TIMESTAMP
            state.stalled = false
        }
        pendingHead = 0
        pendingCount = 0
        firstTimestamp = NO_TIMESTAMP
        for (sensorType in SensorType.values()) {
            measurement.setSampleAgeNanoseconds(
                sensorType,
                SyncedSensorMeasurement.AGE_NOT_AVAILABLE
            )
        }

        numberOfProcessedMeasurements = 0L
        numberOfDiscardedMeasurements = 0L
        mostRecentTimestamp = 0L
    }

    /**
     * Buffered data of a single sensor type.
     *
     * @property type sensor type as in [Sensor.getType].
     */
    private class SensorState(val type: Int) {
        /**
         * Instances available for reuse.
         */
        val free = ArrayDeque<SensorMeasurement<*>>()

        /**
         * Newest timestamp received, or [NO_TIMESTAMP].
         */
        var newestTimestamp = NO_TIMESTAMP

        /**
         * Indicates whether sensor is currently reported as stalled.
         */
        var stalled = false
    }

    companion object {
        /**
         * Default amount of time to keep measurements buffered expressed in nanoseconds. By default
         * this is 200 ms.
         */
        const val DEFAULT_WINDOW_NANOSECONDS = 200_000_000L

        /**
         * Default time after which a sensor without new samples is considered stalled, expressed
         * in nanoseconds. By default this is 1 second.
         */
        const val DEFAULT_STALLED_SENSOR_TIMEOUT_NANOSECONDS = 1_000_000_000L

        /**
         * Maximum number of primary samples that can be pending when using
         * [SyncPolicy.DELAY_AND_INTERPOLATE]. If exceeded, the oldest one is emitted early.
         */
        private const val PENDING_CAPACITY = 1024

        /**
         * Marks an unknown timestamp.
         */
        private const val NO_TIMESTAMP = Long.MIN_VALUE
    }

    /**
     * Interface to notify when a new measurement is available.
     * Notice that notified measurement is reused for memory efficiency.
     *
     * @param M type of measurement.
     * @param C type of collector.
     * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
     * documentation site.
     */
    fun interface OnMeasurementListener<M : SyncedSensorMeasurement<M>, C : SyncedSensorCollector<M, C>> {

        /**
         * Called when a new measurement is available.
         *
         * @param collector collector that raised this event.
         * @param measurement a measurement. Notice that this instance might be reused between
         * consecutive calls.
         */
        fun onMeasurement(
            collector: C,
            measurement: M
        )
    }

    /**
     * Interface to notify when a sensor becomes stalled (stops delivering samples while other
     * sensors keep delivering) or recovers.
     * Detection is evaluated when other sensors deliver samples, so it cannot fire if every
     * sensor stops delivering.
     *
     * @param M type of measurement.
     * @param C type of collector.
     * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
     * documentation site.
     */
    fun interface OnSensorStalledListener<M : SyncedSensorMeasurement<M>, C : SyncedSensorCollector<M, C>> {
        /**
         * Called when a sensor becomes stalled or recovers. Only transitions are notified.
         *
         * @param collector collector that raised this event.
         * @param sensorType sensor whose state has changed.
         * @param stalled true if sensor is now stalled, false if it recovered.
         */
        fun onSensorStalledChanged(
            collector: C,
            sensorType: SensorType,
            stalled: Boolean
        )
    }

    /**
     * Interface to notify when sensor accuracy changes.
     *
     * @param M type of measurement.
     * @param C type of collector.
     * @see "Sensor collectors" page (sensor-collectors.adoc, section "Synced collectors") of the
     * documentation site.
     */
    fun interface OnAccuracyChangedListener<M : SyncedSensorMeasurement<M>, C : SyncedSensorCollector<M, C>> {
        /**
         * Called when accuracy changes.
         *
         * @param collector collector that raised this event.
         * @param sensorType sensor that has changed its accuracy
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            collector: C,
            sensorType: SensorType,
            accuracy: SensorAccuracy
        )
    }
}