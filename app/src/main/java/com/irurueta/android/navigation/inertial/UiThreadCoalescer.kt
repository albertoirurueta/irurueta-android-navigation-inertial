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

import android.os.Handler
import android.os.Looper
import java.util.concurrent.atomic.AtomicReference

/**
 * Runs UI updates on the main thread keeping only the most recent one.
 *
 * Estimator listeners run on the collector thread at the sensor rate (up to several hundred
 * times per second), which is far more often than the display refreshes. Posting every update
 * would flood the main looper, so each new update replaces the one that has not run yet, and at
 * most one task is queued on the main thread at any time.
 */
internal class UiThreadCoalescer {

    private val handler = Handler(Looper.getMainLooper())

    private val pending = AtomicReference<(() -> Unit)?>(null)

    private val drain = Runnable { pending.getAndSet(null)?.invoke() }

    /**
     * Schedules an update on the main thread, replacing any update that has not run yet.
     *
     * @param update work to run on the main thread.
     */
    fun post(update: () -> Unit) {
        if (pending.getAndSet(update) == null) {
            handler.post(drain)
        }
    }

    /**
     * Discards the update that has not run yet, if any.
     */
    fun cancel() {
        pending.set(null)
        handler.removeCallbacks(drain)
    }
}
