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
package com.irurueta.android.navigation.inertial.processors.external

import java.lang.management.ManagementFactory

/**
 * Smallest number of bytes that the current thread allocates while running a block, over several
 * repetitions.
 *
 * One measurement of the bytes allocated by a thread is not reliable: the virtual machine and
 * the coverage agent allocate on the thread now and then (when a method is compiled or
 * deoptimised, for example), so a single window sometimes shows a few bytes for code that
 * allocates nothing. Code that allocates on every call shows it in every window, so the smallest
 * value over several windows is zero only for code that does not allocate.
 *
 * @param repetitions number of measured windows.
 * @param block code to measure; it is run once per window.
 * @return the smallest number of bytes allocated by the current thread in one window.
 */
inline fun minAllocatedBytes(repetitions: Int = 10, block: () -> Unit): Long {
    val bean = ManagementFactory.getThreadMXBean() as com.sun.management.ThreadMXBean
    val threadId = Thread.currentThread().id
    var smallest = Long.MAX_VALUE
    for (repetition in 0 until repetitions) {
        val before = bean.getThreadAllocatedBytes(threadId)
        block()
        val allocated = bean.getThreadAllocatedBytes(threadId) - before
        if (allocated < smallest) {
            smallest = allocated
        }
    }
    return smallest
}
