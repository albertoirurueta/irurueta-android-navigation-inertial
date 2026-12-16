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

import java.util.Random
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.assertThrows
import org.junit.Test

/** Tests of [StepLengthCalibrator]. */
class StepLengthCalibratorTest {

    private val steps = 20
    private val rest = 0.09 + 0.01 * 2.0

    private fun predicted(c: StepLengthCalibrator) = steps * (c.model.c0 + rest)

    @Test
    fun update_exactDistances_convergeToTrueC0() {
        val c = StepLengthCalibrator()
        val trueC0 = 0.7
        repeat(10) {
            val d = steps * (trueC0 + rest)
            assertTrue(c.update(d, 0.25, steps, predicted(c)))
        }
        assertEquals(trueC0, c.model.c0, 1e-2)
        assertEquals(10, c.acceptedCount)
        assertTrue(c.model.c0Variance < 0.0225)
    }

    @Test
    fun update_noisyDistances_convergeWithinUncertainty() {
        val c = StepLengthCalibrator()
        val random = Random(1)
        val trueC0 = 0.65
        repeat(40) {
            val d = steps * (trueC0 + rest) + random.nextGaussian() * 0.5
            c.update(d, 0.25, steps, predicted(c))
        }
        assertEquals(trueC0, c.model.c0, 3.0 * Math.sqrt(c.model.c0Variance) + 1e-3)
        assertEquals(trueC0, c.model.c0, 0.05)
    }

    @Test
    fun update_largeInitialVariance_firstMeasurementDominates() {
        val c = StepLengthCalibrator()
        c.model.setC0(0.5, 100.0)
        val trueC0 = 0.8
        assertTrue(c.update(steps * (trueC0 + rest), 0.25, steps, predicted(c)))
        assertEquals(trueC0, c.model.c0, 1e-3)
    }

    @Test
    fun update_outlier_isRejected() {
        val c = StepLengthCalibrator()
        val before = c.model.c0
        assertFalse(c.update(steps * (before + rest) + 30.0, 0.25, steps, predicted(c)))
        assertEquals(before, c.model.c0, 0.0)
        assertEquals(1, c.rejectedCount)
        assertEquals(0, c.acceptedCount)
    }

    @Test
    fun update_clampsToBounds() {
        val c = StepLengthCalibrator()
        c.gateSigma = 1000.0
        c.model.setC0(0.5, 100.0)
        c.update(steps * (5.0 + rest), 0.25, steps, predicted(c))
        assertEquals(StepLengthCalibrator.DEFAULT_MAXIMUM_C0, c.model.c0, 0.0)
    }

    @Test
    fun update_processNoise_keepsVarianceFromVanishing() {
        val c = StepLengthCalibrator()
        c.processNoise = 0.01
        repeat(50) { c.update(predicted(c), 0.25, steps, predicted(c)) }
        assertTrue(c.model.c0Variance >= 0.01)
    }

    @Test
    fun update_invalidArguments_throw() {
        val c = StepLengthCalibrator()
        assertThrows(IllegalArgumentException::class.java) { c.update(-1.0, 1.0, 1, 1.0) }
        assertThrows(IllegalArgumentException::class.java) { c.update(1.0, 0.0, 1, 1.0) }
        assertThrows(IllegalArgumentException::class.java) { c.update(1.0, 1.0, 0, 1.0) }
        assertThrows(IllegalArgumentException::class.java) { c.update(1.0, 1.0, 1, Double.NaN) }
    }

    @Test
    fun setters_invalid_throw() {
        val c = StepLengthCalibrator()
        assertThrows(IllegalArgumentException::class.java) { c.gateSigma = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { c.processNoise = -1.0 }
        assertThrows(IllegalArgumentException::class.java) { c.minimumC0 = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { c.maximumC0 = Double.NaN }
    }

    @Test
    fun reset_restoresModelAndCounters() {
        val c = StepLengthCalibrator()
        c.update(steps * (0.8 + rest), 0.25, steps, predicted(c))
        c.update(1e6, 0.25, steps, predicted(c))
        c.reset()
        assertEquals(0.5, c.model.c0, 0.0)
        assertEquals(0, c.acceptedCount)
        assertEquals(0, c.rejectedCount)
    }
}
