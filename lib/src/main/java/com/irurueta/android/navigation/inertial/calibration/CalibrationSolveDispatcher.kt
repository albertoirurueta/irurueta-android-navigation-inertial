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
 * Only one solve can be in progress. A solve can be cancelled with [cancel], in which case it is
 * not considered in progress anymore, its events are not notified and its result is discarded,
 * so that a new solve can be started right away. A cancelled solve that has not begun is skipped;
 * one that is already executing cannot be interrupted and finishes silently.
 *
 * @see "Calibration" page (calibration.adoc, section "Solve thread and listener dispatch") of the
 * documentation site.
 */
internal class CalibrationSolveDispatcher {

    /**
     * Indicates whether a solve that has not been cancelled is in progress (until its outcome has
     * been dispatched).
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
        get() = customExecutor ?: synchronized(lock) {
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

    private val lock = Any()

    @Volatile
    private var customExecutor: Executor? = null

    @Volatile
    private var ownedExecutor: ThreadPoolExecutor? = null

    @Volatile
    private var customHandler: Handler? = null

    @Volatile
    private var defaultHandler: Handler? = null

    /**
     * Token of the solve in progress, or [NO_TOKEN] when there is none or it was cancelled.
     */
    @Volatile
    private var activeToken = NO_TOKEN

    private var lastToken = NO_TOKEN

    /**
     * Delivers an event on the callback thread, immediately if already on it.
     *
     * @param event event to be delivered.
     * @return true if the event was delivered or queued, false if the handler rejected it (for
     * instance because its looper has quit).
     */
    fun post(event: () -> Unit): Boolean {
        val h = handler
        return if (Looper.myLooper() === h.looper) {
            event()
            true
        } else {
            h.post(event)
        }
    }

    /**
     * Indicates whether the solve identified by provided token has been cancelled or has finished.
     *
     * @param token token received by the solve.
     * @return true if the solve is not the one in progress anymore.
     */
    fun isCancelled(token: Int): Boolean {
        return activeToken != token
    }

    /**
     * Starts solving on [executor] unless a solve is already in progress.
     *
     * @param solve work to be done on the executor, returning true when it succeeds. It receives
     * the token identifying this solve, which can be used with [isCancelled].
     * @param onStarted notified on the callback thread when the work begins, unless the solve
     * was cancelled.
     * @param onSolved notified on the callback thread with the outcome, unless the solve was
     * cancelled in the meantime.
     * @return true if solving was started, false if a solve was already in progress.
     * @throws IllegalStateException if the executor rejects the work.
     */
    @Throws(IllegalStateException::class)
    fun start(solve: (Int) -> Boolean, onStarted: () -> Unit, onSolved: (Boolean) -> Unit): Boolean {
        val token = synchronized(lock) {
            if (solving) {
                return false
            }
            solving = true
            lastToken++
            activeToken = lastToken
            lastToken
        }
        try {
            executor.execute { run(token, solve, onStarted, onSolved) }
        } catch (e: RejectedExecutionException) {
            finish(token)
            throw IllegalStateException("Solve executor rejected the task", e)
        }
        return true
    }

    /**
     * Discards the solve that is in progress, if any. After this call no solve is in progress.
     */
    fun cancel() {
        synchronized(lock) {
            activeToken = NO_TOKEN
            solving = false
        }
    }

    /**
     * Releases the default executor if no solve is in progress. It is created again on demand.
     * A cancelled solve that is still executing is allowed to finish.
     */
    fun shutdownIfIdle() {
        synchronized(lock) {
            if (solving) {
                return
            }
            ownedExecutor?.shutdown()
            ownedExecutor = null
        }
    }

    private fun run(
        token: Int,
        solve: (Int) -> Boolean,
        onStarted: () -> Unit,
        onSolved: (Boolean) -> Unit
    ) {
        if (isCancelled(token)) {
            return
        }
        post {
            if (!isCancelled(token)) {
                onStarted()
            }
        }
        val success = try {
            solve(token)
        } catch (e: Exception) {
            if (!isCancelled(token)) {
                Log.e(CalibrationSolveDispatcher::class.qualifiedName, "Solve failed", e)
            }
            false
        }
        val delivered = post {
            if (finish(token)) {
                onSolved(success)
            }
        }
        if (!delivered && finish(token)) {
            // the callback thread is gone: the outcome cannot be notified, but the dispatcher
            // must not remain solving forever
            Log.e(
                CalibrationSolveDispatcher::class.qualifiedName,
                "Solve outcome could not be delivered to the callback handler"
            )
        }
    }

    /**
     * Marks the solve identified by provided token as finished.
     *
     * @return true if it was the solve in progress, false if it had been cancelled.
     */
    private fun finish(token: Int): Boolean {
        synchronized(lock) {
            if (activeToken != token) {
                return false
            }
            activeToken = NO_TOKEN
            solving = false
            return true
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

        const val NO_TOKEN = 0
    }
}
