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

package com.irurueta.android.navigation.inertial.processors.pose

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class TiltCorrectionPauseTest {

    @Test
    fun update_beforeTheFirstRest_neverPauses() {
        val pause = TiltCorrectionPause()

        for (second in 0L..10L) {
            assertFalse(pause.update(false, second * SECOND, MAXIMUM))
        }
    }

    @Test
    fun update_afterARest_pausesWhileMovingUpToTheMaximum() {
        val pause = TiltCorrectionPause()

        assertFalse(pause.update(true, 10 * SECOND, MAXIMUM))
        assertTrue(pause.update(false, 11 * SECOND, MAXIMUM))
        assertTrue(pause.update(false, 14 * SECOND, MAXIMUM))
        // too long: the drift of the gyroscope would be worse
        assertFalse(pause.update(false, 15 * SECOND, MAXIMUM))
        assertFalse(pause.update(false, 60 * SECOND, MAXIMUM))
        // a new rest allows a new pause
        assertFalse(pause.update(true, 61 * SECOND, MAXIMUM))
        assertTrue(pause.update(false, 62 * SECOND, MAXIMUM))
    }

    @Test
    fun update_whenMaximumIsZero_neverPauses() {
        val pause = TiltCorrectionPause()

        assertFalse(pause.update(true, SECOND, 0.0))
        assertFalse(pause.update(false, SECOND + 1, 0.0))
    }

    @Test
    fun reset_forgetsTheRest() {
        val pause = TiltCorrectionPause()
        pause.update(true, SECOND, MAXIMUM)

        pause.reset()

        assertFalse(pause.update(false, SECOND + 1, MAXIMUM))
    }

    private companion object {
        const val SECOND = 1_000_000_000L
        const val MAXIMUM = 5.0
    }
}
