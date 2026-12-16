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
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

class BoresightEstimatorTest {

    @Test
    fun walkAlongLine_varianceUnchanged() {
        val estimator = BoresightEstimator()
        val initial = estimator.variance
        for (k in 0 until 200) {
            assertFalse(estimator.update(k * 10_000_000L, 0.3, cos(1.0), sin(1.0)))
        }
        assertEquals(initial, estimator.variance, 0.0)
        assertEquals(0, estimator.updateCount)
        assertEquals(PI * PI, estimator.variance, 1e-12)
    }

    @Test
    fun walkWithTurns_converges() {
        for (deg in doubleArrayOf(0.0, 30.0, 90.0, -120.0)) {
            val bh = Math.toRadians(deg)
            val estimator = BoresightEstimator()
            for (k in 0 until 400) {
                val heading = BoresightEstimator.wrap(0.2 * k)
                val course = heading + bh
                estimator.update(k * 10_000_000L, heading, cos(course), sin(course))
            }
            assertEquals(0.0, BoresightEstimator.wrap(estimator.boresight - bh), 1e-3)
            assertTrue(estimator.standardDeviation < 0.1)
            assertTrue(estimator.updateCount > 0)
        }
    }

    @Test
    fun wrapAround_estimateAcrossPi() {
        val bh = Math.toRadians(179.0)
        val estimator = BoresightEstimator()
        for (k in 0 until 400) {
            val heading = BoresightEstimator.wrap(0.2 * k)
            val course = heading + bh
            estimator.update(k * 10_000_000L, heading, cos(course), sin(course))
        }
        assertEquals(0.0, BoresightEstimator.wrap(estimator.boresight - bh), 1e-3)
        assertTrue(estimator.boresight > -PI && estimator.boresight <= PI)
        assertEquals(PI, BoresightEstimator.wrap(-PI), 1e-12)
        assertEquals(0.5, BoresightEstimator.wrap(0.5 + 4.0 * PI), 1e-9)
    }

    @Test
    fun slowSpeed_ignored() {
        val estimator = BoresightEstimator()
        estimator.update(0L, 0.0, 0.01, 0.0)
        assertFalse(estimator.update(1L, 1.0, 0.01, 0.0))
    }

    @Test
    fun reset_restoresInitialState() {
        val estimator = BoresightEstimator()
        for (k in 0 until 50) {
            val heading = 0.2 * k
            estimator.update(k * 10_000_000L, heading, cos(heading + 1.0), sin(heading + 1.0))
        }
        assertTrue(estimator.updateCount > 0)
        estimator.reset()
        assertEquals(0.0, estimator.boresight, 0.0)
        assertEquals(PI * PI, estimator.variance, 1e-12)
        assertEquals(0, estimator.updateCount)
    }

    @Test(expected = IllegalArgumentException::class)
    fun settings_invalid_throws() {
        BoresightSettings(measurementStandardDeviation = 0.0)
    }
}
