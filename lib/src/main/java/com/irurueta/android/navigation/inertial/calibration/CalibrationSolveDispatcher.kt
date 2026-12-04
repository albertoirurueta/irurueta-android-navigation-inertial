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
package com.irurueta.android.navigation.inertial.calibration

import android.os.Handler
import android.os.Looper
import android.util.Log
import java.util.concurrent.Executor
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.RejectedExecutionException
import java.util.concurrent.ThreadPoolExecutor
import java.util.concurrent.TimeUnit

/**
 * Runs the robust (and potentially slow) solving of a calibration off the thread where results
 * are notified, and dispatches calibrator events to the callback thread.
 *
 * Solving is executed on [executor]. By default, a single daemon thread that is created on demand
 * and released when idle is used. Events ([post]) and the outcome of the solve are delivered on
 * [handler], which by default is bound to the main looper. When an event is posted from the
 * thread of [handler] it is delivered immediately, so ordering between events is preserved.
 *
 * Only one solve can be in progress. A solve can be cancelled with [cancel], in which case its
 * result is discarded and not notified.
 */
internal class CalibrationSolveDispatcher {

    @Volatile
    private var customExecutor: Executor? = null

    @Volatile
    private var ownedExecutor: ThreadPoolExecutor? = null

    @Volatile
    private var customHandler: Handler? = null

    @Volatile
    private var defaultHandler: Handler? = null

    @Volatile
    private var generation = 0

    /**
     * Indicates whether a solve is in progress (until its outcome has been dispatched).
     */
    @Volatile
    var solving = false
        private set

    /**
     * Executor where solving takes place.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var executor: Executor
        get() = customExecutor ?: synchronized(this) {
            ownedExecutor ?: createExecutor().also { ownedExecutor = it }
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!solving)
            customExecutor = value
        }

    /**
     * Handler where events and outcomes are notified.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var handler: Handler
        get() = customHandler ?: defaultHandler ?: Handler(Looper.getMainLooper()).also {
            defaultHandler = it
        }
        @Throws(IllegalStateException::class)
        set(value) {
            check(!solving)
            customHandler = value
        }

    /**
     * Delivers an event on the callback thread, immediately if already on it.
     *
     * @param event event to be delivered.
     */
    fun post(event: () -> Unit) {
        val h = handler
        if (Looper.myLooper() === h.looper) {
            event()
        } else {
            h.post(event)
        }
    }

    /**
     * Starts solving on [executor] unless a solve is already in progress.
     *
     * @param solve work to be done on the executor, returning true when it succeeds.
     * @param onSolved notified on the callback thread with the outcome, unless the solve was
     * cancelled in the meantime.
     * @return true if solving was started, false if a solve was already in progress.
     */
    fun start(solve: () -> Boolean, onSolved: (Boolean) -> Unit): Boolean {
        if (solving) {
            return false
        }
        solving = true
        val startGeneration = generation
        try {
            executor.execute {
                val success = try {
                    solve()
                } catch (e: Exception) {
                    Log.e(CalibrationSolveDispatcher::class.qualifiedName, "Solve failed", e)
                    false
                }
                post {
                    solving = false
                    if (startGeneration == generation) {
                        onSolved(success)
                    } else {
                        shutdownIfIdle()
                    }
                }
            }
        } catch (e: RejectedExecutionException) {
            solving = false
            throw IllegalStateException("Solve executor rejected the task", e)
        }
        return true
    }

    /**
     * Discards the result of a solve that is in progress, if any.
     */
    fun cancel() {
        generation++
    }

    /**
     * Releases the default executor if no solve is in progress. It is created again on demand.
     */
    fun shutdownIfIdle() {
        if (solving) {
            return
        }
        synchronized(this) {
            ownedExecutor?.shutdown()
            ownedExecutor = null
        }
    }

    private fun createExecutor(): ThreadPoolExecutor {
        val executor = ThreadPoolExecutor(
            1, 1, KEEP_ALIVE_SECONDS, TimeUnit.SECONDS, LinkedBlockingQueue()
        ) { runnable ->
            Thread(runnable, "CalibrationSolve").apply { isDaemon = true }
        }
        executor.allowCoreThreadTimeOut(true)
        return executor
    }

    private companion object {
        const val KEEP_ALIVE_SECONDS = 5L
    }
}
