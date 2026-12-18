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

import java.util.concurrent.Executor

/**
 * Test double of [RttRangingSource] that delivers the ranges given to [emit].
 */
class FakeRttRangingSource : RttRangingSource {

    override var listener: RttRangingSource.Listener? = null

    var startCount = 0
        private set

    var stopCount = 0
        private set

    var started = false
        private set

    override fun start() {
        startCount++
        started = true
    }

    override fun stop() {
        stopCount++
        started = false
    }

    /**
     * Delivers the ranges of one ranging result to the listener, only while started.
     */
    fun emit(vararg ranges: RttRange) {
        if (started) listener?.onRanges(ranges.asList())
    }
}

/**
 * Backend double that records requests and answers when told.
 */
class FakeRttBackend(override val maxPeers: Int, override var isAvailable: Boolean = true) :
    RttRangingBackend {

    val requests = ArrayList<List<String>>()

    var pending: RttRangingBackend.Callback? = null

    var released = false

    override var availabilityListener: (() -> Unit)? = null

    override fun startRanging(ids: List<String>, executor: Executor, callback: RttRangingBackend.Callback) {
        requests.add(ids)
        pending = callback
    }

    override fun release() {
        released = true
    }
}
