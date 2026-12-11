/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement

/**
 * Base class for sensor collectors.
 * This collector does not have an internal buffer.
 *
 * A collector registers a listener for one Android sensor at the requested [sensorDelay],
 * converts each sensor event into a measurement and notifies it. Subclasses only declare the
 * sensor and how its events are converted. Use a synced collector instead when samples of
 * several sensors must be aligned in time, since separate collectors notify independently and
 * their samples have different timestamps.
 *
 * Sensor events are delivered on a dedicated background thread owned by the collector, which is
 * created by [start] and terminated by [stop]. Hence, by default [measurementListener] is
 * notified on that thread, not on the main thread, and the notified measurement instance is
 * reused between calls for memory efficiency. Set [listenerHandler] to be notified on another
 * thread (e.g. the main thread); in that case each notification is a copy of the measurement
 * that can be safely retained.
 *
 * @property context Android context.
 * @property sensorDelay Delay of sensor between samples.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @property measurementListener listener to notify new measurements. It must be noticed that
 * measurements notification might be delayed.
 *
 * @param M type of measurement.
 * @param C type of collector.
 * @see "Sensor collectors" page (sensor-collectors.adoc) of the documentation site.
 */
abstract class SensorCollector<M: SensorMeasurement<M>, C: SensorCollector<M, C>>(
    val context: Context,
    val sensorDelay: SensorDelay = SensorDelay.FASTEST,
    var accuracyChangedListener: OnAccuracyChangedListener<M, C>?,
    var measurementListener: OnMeasurementListener<M, C>?
) {

    /**
     * Internal listener to handle sensor events.
     */
    private val sensorEventListener = object : SensorEventListener {
        /**
         * Called when new measurement is received.
         *
         * @param event contains measurement data.
         */
        override fun onSensorChanged(event: SensorEvent?) {
            if (event == null) {
                return
            }

            // ignore events still in flight after stop, or from the thread of a previous run
            if (!acceptingEvents || callbackThread.isCurrentThreadStale()) {
                return
            }

            if (updateMeasurementWithSensorEvent(measurement, event)) {

                mostRecentTimestamp = measurement.timestamp
                numberOfProcessedMeasurements += 1

                notifyMeasurement()
            }
        }

        /**
         * Called when sensor accuracy changes.
         *
         * @param sensor sensor whose accuracy has changed.
         * @param accuracy new accuracy.
         */
        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
            processAccuracyChanged(sensor, accuracy)
        }
    }

    /**
     * Owns the thread where sensor events are delivered.
     */
    private val callbackThread = SensorCallbackThread(javaClass.simpleName)

    /**
     * Guards start and stop transitions.
     */
    private val lock = Any()

    /**
     * Indicates whether sensor events are accepted. It becomes false when [stop] is called and
     * true again when [start] is called, so events still in flight after [stop] are ignored.
     */
    @Volatile
    private var acceptingEvents = true

    /**
     * Handler where [measurementListener] notifications are posted, or null (default) to notify
     * directly on the collector thread.
     * When set, a copy of the measurement is posted for every notification (which allocates), so
     * the notified instance is never rewritten by the collector thread while it is being read.
     * When null, the notified measurement is reused between consecutive notifications and must
     * not be retained nor accessed from other threads.
     * It applies to measurement and accuracy notifications.
     */
    @Volatile
    var listenerHandler: Handler? = null

    /**
     * System sensor manager.
     */
    protected val sensorManager: SensorManager? by lazy {
        context.getSystemService(Context.SENSOR_SERVICE) as SensorManager?
    }

    /**
     * Instance of measurement being reused and notified after conversion of sensor events.
     */
    protected abstract val measurement: M

    /**
     * Sensor being used to obtain measurements or null if not available.
     * This can be used to obtain additional information about the sensor.
     * @see sensorAvailable
     */
    abstract val sensor: Sensor?

    /**
     * Indicates whether requested sensor is available or not on this device. [start] fails when
     * it is not.
     */
    open val sensorAvailable: Boolean
        get() = sensor != null

    /**
     * Timestamp when collector started expressed as a monotonically increasing timestamp in
     * nanoseconds as indicated by [SystemClock.elapsedRealtimeNanos].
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
     * Gets number of processed measurements since this collector started. It is reset to zero by
     * [stop].
     */
    @Volatile
    var numberOfProcessedMeasurements: Long = 0
        private set

    /**
     * Gets most recent timestamp of all measurements processed so far.
     * Timestamp is expressed in nanoseconds by a monotonic clock based on
     * [SystemClock.elapsedRealtimeNanos].
     */
    @Volatile
    var mostRecentTimestamp: Long = 0L
        private set

    /**
     * Starts collecting sensor measurements.
     * Nothing is done if this collector is already running. If the sensor cannot be registered,
     * nothing remains registered and this collector is not running.
     *
     * @param startTimestamp monotonically increasing timestamp when collector starts. If not
     * provided, system clock is used by default, otherwise, the value can be provided to sync
     * multiple sensor collector instances. It is informational and not used to discard events.
     * @return true if sensor is available and was successfully enabled, false if sensor could not
     * be started or is already running.
     */
    fun start(startTimestamp: Long = SystemClock.elapsedRealtimeNanos()): Boolean {
        val registered = synchronized(lock) {
            if (running) return false

            val sensor = this.sensor ?: return false
            val sensorManager = this.sensorManager ?: return false
            this.startTimestamp = startTimestamp

            acceptingEvents = true
            callbackThread.start()
            val registered = sensorManager.registerListener(
                sensorEventListener,
                sensor,
                sensorDelay.value,
                callbackThread.handler
            )
            if (!registered) {
                sensorManager.unregisterListener(sensorEventListener, sensor)
                acceptingEvents = false
            }
            running = registered
            registered
        }
        if (!registered) {
            callbackThread.stop()
        }
        return registered
    }

    /**
     * Stops collecting sensor measurements.
     * The listener is always unregistered, counters are reset and the callback thread is
     * terminated, so this method can be safely called several times.
     */
    fun stop() {
        synchronized(lock) {
            val sensor = this.sensor
            if (sensor != null) {
                sensorManager?.unregisterListener(sensorEventListener, sensor)
            } else {
                sensorManager?.unregisterListener(sensorEventListener)
            }

            acceptingEvents = false
            numberOfProcessedMeasurements = 0
            mostRecentTimestamp = 0L
            running = false
        }
        callbackThread.stop()
    }

    /**
     * Notifies an accuracy change to [accuracyChangedListener], either directly or posting it to
     * [listenerHandler] when set.
     *
     * @param accuracy new accuracy, or null if unknown.
     */
    @Suppress("UNCHECKED_CAST")
    protected fun notifyAccuracyChanged(accuracy: SensorAccuracy?) {
        val listener = accuracyChangedListener ?: return
        val collector = this as C
        val handler = listenerHandler
        if (handler == null) {
            listener.onAccuracyChanged(collector, accuracy)
        } else {
            SensorCallbackThread.post(handler) {
                Runnable { listener.onAccuracyChanged(collector, accuracy) }
            }
        }
    }

    /**
     * Notifies current measurement to [measurementListener], either directly or posting a copy to
     * [listenerHandler] when set.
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
     * Updates measurement values with provided [SensorEvent].
     *
     * @param measurement measurement to be updated.
     * @param event event containing data to update measurement.
     * @return true if measurement was successfully updated, false otherwise.
     */
    protected abstract fun updateMeasurementWithSensorEvent(
        measurement: M,
        event: SensorEvent?
    ): Boolean

    /**
     * Processes accuracy changed event for proper notification.
     *
     * @param sensor sensor whose accuracy has changed.
     * @param accuracy new accuracy.
     */
    protected abstract fun processAccuracyChanged(sensor: Sensor?, accuracy: Int)

    /**
     * Interface to notify when sensor accuracy changes.
     * It is called on the collector thread, or on [listenerHandler] when set.
     *
     * @param M type of measurement.
     * @param C type of collector.
     * @see "Sensor collectors" page (sensor-collectors.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener<M: SensorMeasurement<M>, C: SensorCollector<M, C>> {
        /**
         * Called when accuracy changes.
         *
         * @param collector collector that raised this event.
         * @param accuracy new accuracy, or null if Android reported a value that is not one of
         * the known accuracy levels.
         */
        fun onAccuracyChanged(
            collector: C,
            accuracy: SensorAccuracy?
        )
    }

    /**
     * Interface to notify when a new measurement is available.
     * Notice that notified measurements from multiple collectors of different sensors, might be
     * out of order.
     * Notice that notified measurement is reused for memory efficiency.
     *
     * @param M type of measurement.
     * @param C type of collector.
     * @see "Sensor collectors" page (sensor-collectors.adoc) of the documentation site.
     */
    fun interface OnMeasurementListener<M: SensorMeasurement<M>, C: SensorCollector<M, C>> {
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
}