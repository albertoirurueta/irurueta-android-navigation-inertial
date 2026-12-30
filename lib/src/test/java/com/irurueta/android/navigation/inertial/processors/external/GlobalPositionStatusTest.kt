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

import org.junit.Assert.assertEquals
import org.junit.Test

class GlobalPositionStatusTest {

    @Test
    fun globalPositionStatus_hasExpectedNumberOfElements() {
        assertEquals(6, GlobalPositionStatus.entries.size)
    }

    @Test
    fun globalPositionStatus_hasExpectedElementsInOrder() {
        assertEquals(
            listOf(
                GlobalPositionStatus.AVAILABLE,
                GlobalPositionStatus.TOO_OLD,
                GlobalPositionStatus.IN_FUTURE,
                GlobalPositionStatus.NOT_ALIGNED,
                GlobalPositionStatus.NO_GEO_REFERENCE,
                GlobalPositionStatus.NOT_AVAILABLE
            ),
            GlobalPositionStatus.entries.toList()
        )
    }
}
