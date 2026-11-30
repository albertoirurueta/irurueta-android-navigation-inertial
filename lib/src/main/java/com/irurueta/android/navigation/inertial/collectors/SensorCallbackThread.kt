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

import android.os.Handler
import android.os.HandlerThread

/**
 * Owns a dedicated [HandlerThread] on which sensor events are delivered, so that sensor
 * processing does not run on the main thread.
 *
 * The thread is created by [start] and terminated by [stop]. Both methods are idempotent.
 *
 * @property name base name of the thread. The thread is named "<name>-sensors".
 */
internal class SensorCallbackThread(private val name: String) {

    private var thread: HandlerThread? = null

    /**
     * Handler bound to the callback thread, or null when not running.
     */
    @Volatile
    var handler: Handler? = null
        private set

    /**
     * Indicates whether the callback thread is running.
     */
    val isRunning: Boolean
        get() = thread != null

    /**
     * Starts the callback thread if it is not already running.
     */
    @Synchronized
    fun start() {
        if (thread != null) {
            return
        }
        val newThread = HandlerThread("$name-sensors")
        newThread.start()
        thread = newThread
        handler = Handler(newThread.looper)
    }

    /**
     * Stops the callback thread, if running, processing already queued work first, and waits
     * for it to finish for a short time.
     */
    @Synchronized
    fun stop() {
        val currentThread = thread ?: return
        thread = null
        handler = null
        currentThread.quitSafely()
        if (Thread.currentThread() === currentThread) {
            // stopped from its own callbacks: it cannot wait for itself
            return
        }
        try {
            currentThread.join(JOIN_TIMEOUT_MILLIS)
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    companion object {
        /**
         * Maximum time to wait for the thread to finish, in milliseconds.
         */
        private const val JOIN_TIMEOUT_MILLIS = 500L

        /**
         * Posts work to a listener handler when one is provided.
         * The runnable is only created (e.g. copying a measurement) when a handler is set, so the
         * default path, where the listener is invoked directly, does not allocate.
         *
         * @param listenerHandler handler where work is posted, or null to not post anything.
         * @param runnableFactory creates the work to be delivered.
         * @return true if work was posted, false if no handler was provided and the caller must
         * deliver the event directly.
         */
        fun post(listenerHandler: Handler?, runnableFactory: () -> Runnable): Boolean {
            if (listenerHandler == null) {
                return false
            }
            return listenerHandler.post(runnableFactory())
        }
    }
}
