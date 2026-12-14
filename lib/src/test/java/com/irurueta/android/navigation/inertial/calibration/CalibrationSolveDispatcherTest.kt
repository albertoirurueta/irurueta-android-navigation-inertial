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
import android.os.HandlerThread
import android.os.Looper
import com.irurueta.android.navigation.inertial.releaseMocks
import io.mockk.mockk
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf

@RunWith(RobolectricTestRunner::class)
class CalibrationSolveDispatcherTest {

    @Test
    fun start_withDirectExecutor_solvesAndNotifiesInline() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { it.run() }
        var outcome: Boolean? = null

        assertTrue(dispatcher.start({ true }, { }, { outcome = it }))

        assertEquals(true, outcome)
        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_whenSolveThrows_notifiesFailureAndIsNotSolving() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { it.run() }
        var outcome: Boolean? = null

        assertTrue(dispatcher.start({ throw IllegalArgumentException() }, { }, { outcome = it }))

        assertEquals(false, outcome)
        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_whenSolving_returnsFalseAndRejectsConfigurationChanges() {
        val dispatcher = CalibrationSolveDispatcher()
        val pending = mutableListOf<Runnable>()
        dispatcher.executor = Executor { pending.add(it) }
        var notified = 0

        assertTrue(dispatcher.start({ true }, { }, { notified++ }))
        assertTrue(dispatcher.solving)

        assertFalse(dispatcher.start({ true }, { }, { notified++ }))
        assertEquals(1, pending.size)
        assertThrows(IllegalStateException::class.java) {
            dispatcher.executor = Executor { it.run() }
        }
        assertThrows(IllegalStateException::class.java) {
            dispatcher.handler = Handler(Looper.getMainLooper())
        }

        pending[0].run()

        assertFalse(dispatcher.solving)
        assertEquals(1, notified)
    }

    @Test
    fun start_notifiesStartedBeforeOutcome() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { it.run() }
        val events = mutableListOf<String>()

        assertTrue(dispatcher.start({
            events.add("solve")
            true
        }, { events.add("started") }, { events.add("solved") }))

        assertEquals(listOf("started", "solve", "solved"), events)
    }

    @Test
    fun cancel_beforeSolveBegins_skipsSolveAndNotifiesNothing() {
        val dispatcher = CalibrationSolveDispatcher()
        val pending = mutableListOf<Runnable>()
        dispatcher.executor = Executor { pending.add(it) }
        val events = mutableListOf<String>()

        assertTrue(dispatcher.start({
            events.add("solve")
            true
        }, { events.add("started") }, { events.add("solved") }))
        dispatcher.cancel()

        // a cancelled solve is not in progress anymore
        assertFalse(dispatcher.solving)

        pending[0].run()

        assertTrue(events.isEmpty())
        assertFalse(dispatcher.solving)
    }

    @Test
    fun cancel_whileSolveExecutes_discardsOutcomeAndReportsCancellation() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { it.run() }
        val cancelled = mutableListOf<Boolean>()
        var notified = false

        assertTrue(dispatcher.start({ token ->
            cancelled.add(dispatcher.isCancelled(token))
            dispatcher.cancel()
            cancelled.add(dispatcher.isCancelled(token))
            true
        }, { }, { notified = true }))

        assertEquals(listOf(false, true), cancelled)
        assertFalse(notified)
        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_afterCancel_isAllowedAndOnlyNewSolveIsNotified() {
        val dispatcher = CalibrationSolveDispatcher()
        val pending = mutableListOf<Runnable>()
        dispatcher.executor = Executor { pending.add(it) }
        val outcomes = mutableListOf<String>()

        assertTrue(dispatcher.start({ true }, { }, { outcomes.add("first") }))
        dispatcher.cancel()
        assertTrue(dispatcher.start({ true }, { }, { outcomes.add("second") }))
        assertTrue(dispatcher.solving)

        pending[0].run()
        assertTrue(dispatcher.solving)
        pending[1].run()

        assertEquals(listOf("second"), outcomes)
        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_whenHandlerRejectsOutcome_isNotSolvingAnymore() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { it.run() }
        val thread = HandlerThread("quit").apply { start() }
        val handler = Handler(thread.looper)
        thread.quit()
        thread.join()
        dispatcher.handler = handler
        var notified = false

        assertTrue(dispatcher.start({ true }, { }, { notified = true }))

        assertFalse(notified)
        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_whenExecutorRejects_throwsAndIsNotSolving() {
        val dispatcher = CalibrationSolveDispatcher()
        dispatcher.executor = Executor { throw java.util.concurrent.RejectedExecutionException() }

        assertThrows(IllegalStateException::class.java) {
            dispatcher.start({ true }, { }, { })
        }

        assertFalse(dispatcher.solving)
    }

    @Test
    fun start_withDefaultExecutor_solvesOnDaemonThreadAndNotifiesOnCallbackThread() {
        val dispatcher = CalibrationSolveDispatcher()
        val solveThread = AtomicReference<Thread>()
        val callbackThread = AtomicReference<Thread>()
        val done = CountDownLatch(1)

        assertTrue(dispatcher.start({
            solveThread.set(Thread.currentThread())
            true
        }, { }, {
            callbackThread.set(Thread.currentThread())
            done.countDown()
        }))
        awaitIdlingLooper(done)

        assertNotNull(solveThread.get())
        assertNotEquals(Thread.currentThread(), solveThread.get())
        assertTrue(solveThread.get().isDaemon)
        assertSame(Thread.currentThread(), callbackThread.get())
        assertFalse(dispatcher.solving)

        dispatcher.shutdownIfIdle()
    }

    @Test
    fun shutdownIfIdle_whenSolving_keepsExecutorAndWhenIdleCreatesNewOneOnDemand() {
        val dispatcher = CalibrationSolveDispatcher()
        val release = CountDownLatch(1)
        val done = CountDownLatch(1)
        val first = dispatcher.executor

        assertTrue(dispatcher.start({
            release.await(5, TimeUnit.SECONDS)
        }, { }, { done.countDown() }))

        dispatcher.shutdownIfIdle()
        assertSame(first, dispatcher.executor)

        release.countDown()
        awaitIdlingLooper(done)
        dispatcher.shutdownIfIdle()

        val second = dispatcher.executor
        assertNotEquals(first, second)
        dispatcher.shutdownIfIdle()
    }

    @Test
    fun post_whenOnCallbackThread_deliversImmediately() {
        val dispatcher = CalibrationSolveDispatcher()
        var delivered = false

        dispatcher.post { delivered = true }

        assertTrue(delivered)
    }

    @Test
    fun post_whenOnAnotherThread_deliversThroughHandler() {
        val dispatcher = CalibrationSolveDispatcher()
        val callbackThread = AtomicReference<Thread>()
        val done = CountDownLatch(1)

        val thread = Thread {
            dispatcher.post {
                callbackThread.set(Thread.currentThread())
                done.countDown()
            }
        }
        thread.start()
        thread.join()
        assertNull(callbackThread.get())

        awaitIdlingLooper(done)
        assertSame(Thread.currentThread(), callbackThread.get())
    }

    @Test
    fun handler_whenSet_isUsed() {
        val dispatcher = CalibrationSolveDispatcher()
        val handler = mockk<Handler>()

        dispatcher.handler = handler

        assertSame(handler, dispatcher.handler)
    }

    private fun awaitIdlingLooper(latch: CountDownLatch) {
        val deadline = System.currentTimeMillis() + 5000
        while (latch.count > 0 && System.currentTimeMillis() < deadline) {
            shadowOf(Looper.getMainLooper()).idle()
            Thread.sleep(5)
        }
        assertEquals(0L, latch.count)
    }

    companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
