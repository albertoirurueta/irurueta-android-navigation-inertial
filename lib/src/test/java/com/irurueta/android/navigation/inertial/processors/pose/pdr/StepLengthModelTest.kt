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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

/** Tests of [StepLengthModel] and [StepLengthSettings]. */
class StepLengthModelTest {

    @Test
    fun settings_defaults_areDocumented() {
        val s = StepLengthSettings()
        assertEquals(0.5, s.c0, 0.0)
        assertEquals(0.05, s.c1, 0.0)
        assertEquals(0.01, s.c2, 0.0)
        assertEquals(0.0, s.c3, 0.0)
        assertEquals(0.0225, s.c0Variance, 0.0)
    }

    @Test
    fun settings_invalidValues_throw() {
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c0 = 0.0) }
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c0 = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c1 = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c2 = Double.POSITIVE_INFINITY) }
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c3 = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { StepLengthSettings(c0Variance = 0.0) }
    }

    @Test
    fun stepLength_matchesEquation() {
        val model = StepLengthModel()
        model.settings = StepLengthSettings(c0 = 0.6, c1 = 0.1, c2 = 0.02, c3 = 0.3)

        val result = model.stepLength(0.5, 4.0, 0.1)

        assertEquals(0.6 + 0.1 / 0.5 + 0.02 * 4.0 + 0.3 * 0.1, result, 1e-12)
    }

    @Test
    fun stepLength_defaultSlope_isZero() {
        val model = StepLengthModel()
        assertEquals(model.stepLength(0.55, 2.0, 0.0), model.stepLength(0.55, 2.0), 0.0)
    }

    @Test
    fun stepLength_negativeResult_isClampedToZero() {
        val model = StepLengthModel()
        model.settings = StepLengthSettings(c0 = 0.1, c3 = 1.0)
        assertEquals(0.0, model.stepLength(1.0, 0.0, -1.0), 0.0)
    }

    @Test
    fun stepLength_invalidArguments_throw() {
        val model = StepLengthModel()
        assertThrows(IllegalArgumentException::class.java) { model.stepLength(0.0, 1.0) }
        assertThrows(IllegalArgumentException::class.java) { model.stepLength(Double.NaN, 1.0) }
        assertThrows(IllegalArgumentException::class.java) { model.stepLength(0.5, -1.0) }
        assertThrows(IllegalArgumentException::class.java) { model.stepLength(0.5, 1.0, Double.NaN) }
    }

    @Test
    fun setC0_updatesValuesAndVariance() {
        val model = StepLengthModel()
        model.setC0(0.7, 0.01)
        assertEquals(0.7, model.c0, 0.0)
        assertEquals(0.01, model.c0Variance, 0.0)
        assertEquals(0.01, model.stepLengthVariance(), 0.0)
    }

    @Test
    fun setC0_invalid_throws() {
        val model = StepLengthModel()
        assertThrows(IllegalArgumentException::class.java) { model.setC0(0.0, 0.01) }
        assertThrows(IllegalArgumentException::class.java) { model.setC0(0.7, 0.0) }
    }

    @Test
    fun reset_restoresSettings() {
        val model = StepLengthModel()
        model.setC0(0.9, 0.001)
        model.reset()
        assertEquals(0.5, model.c0, 0.0)
        assertEquals(0.0225, model.c0Variance, 0.0)
    }

    @Test
    fun settings_whenSet_resetsC0() {
        val model = StepLengthModel()
        model.settings = StepLengthSettings(c0 = 0.8, c0Variance = 0.5)
        assertEquals(0.8, model.c0, 0.0)
        assertEquals(0.5, model.c0Variance, 0.0)
    }
}
