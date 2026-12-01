/*
 * Copyright (C) 2021 Alberto Irurueta Carro (alberto@irurueta.com)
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
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference

@RunWith(RobolectricTestRunner::class)
class SensorCallbackThreadTest {

    @Test
    fun constructor_whenCreated_isNotRunning() {
        val thread = SensorCallbackThread("test")

        assertFalse(thread.isRunning)
        assertNull(thread.handler)
    }

    @Test
    fun start_whenStarted_isRunningWithHandler() {
        val thread = SensorCallbackThread("test")
        try {
            thread.start()

            assertTrue(thread.isRunning)
            assertNotNull(thread.handler)
        } finally {
            thread.stop()
        }
    }

    @Test
    fun start_whenCalledTwice_keepsSameHandler() {
        val thread = SensorCallbackThread("test")
        try {
            thread.start()
            val handler = thread.handler
            thread.start()

            assertSame(handler, thread.handler)
            assertTrue(thread.isRunning)
        } finally {
            thread.stop()
        }
    }

    @Test
    fun stop_whenNotStarted_doesNothing() {
        val thread = SensorCallbackThread("test")

        thread.stop()

        assertFalse(thread.isRunning)
    }

    @Test
    fun stop_whenStarted_stopsAndAllowsRestart() {
        val thread = SensorCallbackThread("test")
        thread.start()

        thread.stop()
        thread.stop()

        assertFalse(thread.isRunning)
        assertNull(thread.handler)

        thread.start()
        try {
            assertTrue(thread.isRunning)
        } finally {
            thread.stop()
        }
    }

    @Test
    fun handler_whenPostingWork_runsOffCallingThreadWithExpectedName() {
        val thread = SensorCallbackThread("test")
        val latch = CountDownLatch(1)
        val workThread = AtomicReference<Thread>()
        try {
            thread.start()
            thread.handler?.post {
                workThread.set(Thread.currentThread())
                latch.countDown()
            }

            assertTrue(latch.await(5, TimeUnit.SECONDS))
            assertNotEquals(Thread.currentThread(), workThread.get())
            assertEquals("test-sensors", workThread.get().name)
        } finally {
            thread.stop()
        }
    }

    @Test
    fun post_whenNoHandler_returnsFalseAndDoesNotCreateRunnable() {
        var created = false

        val posted = SensorCallbackThread.post(null) {
            created = true
            Runnable { }
        }

        assertFalse(posted)
        assertFalse(created)
    }

    @Test
    fun post_whenHandler_postsRunnable() {
        val thread = SensorCallbackThread("test")
        val latch = CountDownLatch(1)
        try {
            thread.start()
            val handler: Handler? = thread.handler

            val posted = SensorCallbackThread.post(handler) { Runnable { latch.countDown() } }

            assertTrue(posted)
            assertTrue(latch.await(5, TimeUnit.SECONDS))
        } finally {
            thread.stop()
        }
    }
}
