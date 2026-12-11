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
import android.util.Log
import com.irurueta.navigation.NavigationException
import java.util.concurrent.Executor

/**
 * Base class of the calibrators that solve their calibration off the thread where sensor
 * measurements and listener notifications are delivered.
 *
 * Solving a calibration (specially a robust one) can take seconds, so it is not executed on the
 * sensor callback thread nor on the caller's thread. Instead:
 * - [solve] builds the internal calibrators on the calling thread ([prepareToSolve]) with the
 * settings in force at that moment, and dispatches [internalCalibrate] to [solveExecutor].
 * - Solving started and the outcome of the solve are notified on [callbackHandler]
 * ([notifySolvingStarted], [notifySolved]).
 * - Only one solve can be in progress ([isSolving]). Checking, preparing and dispatching are
 * atomic, so a second request cannot replace the internal calibrators of a solve that has
 * already been dispatched.
 * - A solve can be discarded ([discardSolveInProgress], used when calibrator is stopped): it is
 * not in progress anymore, nothing is notified for it, its internal calibrators are dropped
 * ([discardSolveResults]) and it cannot write into a later run ([publishUnlessSolveCancelled],
 * [resetForNewRun]). A discarded solve that has not begun is skipped; one that is already
 * executing cannot be interrupted and finishes silently.
 *
 * @see "Calibration" page (calibration.adoc, section "Solve thread and listener dispatch") of the
 * documentation site.
 */
abstract class BackgroundSolvingCalibrator {

    /**
     * Indicates whether a calibration solve is currently in progress. A solve discarded when
     * calibrator is stopped is not in progress.
     * While solving, calibrator cannot be started and [solveExecutor] and [callbackHandler]
     * cannot be changed.
     */
    val isSolving: Boolean
        get() = solveDispatcher.solving

    /**
     * Gets or sets the executor where the (potentially slow) calibration solving is run, so that
     * the thread where results are notified is never blocked.
     * By default a single daemon thread is used, which is created on demand and released when
     * calibrator is stopped while idle.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var solveExecutor: Executor
        get() = solveDispatcher.executor
        @Throws(IllegalStateException::class)
        set(value) {
            solveDispatcher.executor = value
        }

    /**
     * Gets or sets the handler where ready to solve, stopped, solving started, completed and
     * error (when solving) events are notified. By default it is bound to the main looper.
     *
     * @throws IllegalStateException if set while a solve is in progress.
     */
    var callbackHandler: Handler
        get() = solveDispatcher.handler
        @Throws(IllegalStateException::class)
        set(value) {
            solveDispatcher.handler = value
        }

    private val solveDispatcher = CalibrationSolveDispatcher()

    private val solveLock = Any()

    private val solveToken = ThreadLocal<Int>()

    /**
     * Solves calibration on [solveExecutor] while keeping track that a solve is in progress, so
     * that it cannot be reentered nor calibrator started meanwhile.
     *
     * @return true if solving has been started, false if a solve was already in progress.
     * @throws IllegalStateException if no suitable internal calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    protected fun solve(): Boolean {
        // a solve is checked, prepared and dispatched atomically, so that a second request (for
        // instance calibrate() called from the ready listener when calibration is also solved
        // automatically) cannot replace the internal calibrators of a solve already dispatched
        synchronized(solveLock) {
            if (isSolving) {
                return false
            }

            // internal calibrators are built now, so that settings changed after measurements were
            // collected are taken into account
            prepareToSolve()

            return solveDispatcher.start({ token ->
                solveToken.set(token)
                try {
                    internalCalibrate()
                    true
                } catch (e: NavigationException) {
                    Log.e(this::class.qualifiedName, "Calibration estimation failed", e)
                    false
                } finally {
                    solveToken.remove()
                }
            }, ::notifySolvingStarted, ::notifySolved)
        }
    }

    /**
     * Indicates whether the solve being executed on the current thread has been cancelled.
     * Must only be called from [internalCalibrate].
     *
     * @return true if the solve has been cancelled and its results must not be published.
     */
    protected fun isSolveCancelled(): Boolean {
        val token = solveToken.get() ?: return false
        return solveDispatcher.isCancelled(token)
    }

    /**
     * Publishes intermediate state of the solve being executed on the current thread, unless
     * it has been cancelled. This cannot interleave with [resetForNewRun], so a cancelled solve
     * never writes into a later run.
     *
     * @param publication assignments to be made.
     * @return true if the publication was made, false if the solve was cancelled.
     */
    protected fun publishUnlessSolveCancelled(publication: () -> Unit): Boolean {
        synchronized(solveLock) {
            if (isSolveCancelled()) {
                return false
            }
            publication()
            return true
        }
    }

    /**
     * Resets calibrator to its initial state before a new run. A cancelled solve that is still
     * executing cannot publish into the new run.
     */
    protected fun resetForNewRun() {
        synchronized(solveLock) {
            reset()
        }
    }

    /**
     * Discards the solve in progress, if any: nothing is notified for it, it is not in progress
     * anymore and its internal calibrators are dropped, so that its result is never exposed.
     */
    protected fun discardSolveInProgress() {
        synchronized(solveLock) {
            val discarded = isSolving
            solveDispatcher.cancel()
            if (discarded) {
                discardSolveResults()
            }
        }
    }

    /**
     * Releases the default solve executor if no solve is in progress. It is created again on
     * demand.
     */
    protected fun releaseSolveExecutorIfIdle() {
        solveDispatcher.shutdownIfIdle()
    }

    /**
     * Notifies an event on [callbackHandler] (immediately if already on its thread).
     *
     * @param event event to be notified.
     */
    protected fun notifyOnCallbackThread(event: () -> Unit) {
        solveDispatcher.post(event)
    }

    /**
     * Starts estimators that run along with measurement collection (for instance gravity norm
     * estimation). Called when calibrator starts, before measurements are collected. Does nothing by default.
     *
     * @throws IllegalStateException if a required sensor is missing.
     */
    @Throws(IllegalStateException::class)
    protected open fun startAuxiliaryEstimators() {
        // no auxiliary estimators by default
    }

    /**
     * Stops estimators started by [startAuxiliaryEstimators] that are still running. Called when
     * calibrator stops or fails to start. Does nothing by default.
     */
    protected open fun stopAuxiliaryEstimators() {
        // no auxiliary estimators by default
    }

    /**
     * Notifies that solving has started. Called on [callbackHandler].
     */
    protected abstract fun notifySolvingStarted()

    /**
     * Notifies the outcome of a solve. Called on [callbackHandler].
     *
     * @param success true if calibration was solved, false if a numerical error occurred.
     */
    protected abstract fun notifySolved(success: Boolean)

    /**
     * Drops the internal calibrators of a solve that has been discarded, so that estimated
     * values of a discarded solve are never exposed. Collected measurements are kept, so
     * calibration can be solved again.
     */
    protected abstract fun discardSolveResults()

    /**
     * Builds the internal calibrators using collected measurements and current settings.
     * This is executed on the thread starting the solve, right before [internalCalibrate] is
     * dispatched to the solve executor.
     *
     * @throws IllegalStateException if no suitable calibrator can be built.
     */
    @Throws(IllegalStateException::class)
    protected abstract fun prepareToSolve()

    /**
     * Internally solves calibration using collected measurements without checking pre-requisites
     * (if either calibrator is already running or enough measurements are available).
     * This is executed on [solveExecutor], so it must not notify listeners.
     *
     * @throws NavigationException if a numerical error occurs while solving.
     */
    @Throws(NavigationException::class)
    protected abstract fun internalCalibrate()

    /**
     * Resets calibrator to its initial state.
     */
    protected abstract fun reset()
}
