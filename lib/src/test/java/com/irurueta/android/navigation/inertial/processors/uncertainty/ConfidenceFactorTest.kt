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

package com.irurueta.android.navigation.inertial.processors.uncertainty

import com.irurueta.statistics.ChiSqDist
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Test

class ConfidenceFactorTest {

    @Test
    fun defaultConfidence_isNinetyFivePercent() {
        assertEquals(0.95, ConfidenceFactor.DEFAULT_CONFIDENCE, 0.0)
    }

    @Test
    fun perAxis_returnsExpectedFactors() {
        assertEquals(2.0, ConfidenceFactor.perAxis(0.9544997361036416), 1e-6)
        assertEquals(1.959964, ConfidenceFactor.perAxis(0.95), 1e-5)
        assertEquals(1.0, ConfidenceFactor.perAxis(0.6826894921370859), 1e-6)
    }

    @Test
    fun joint_oneDimension_equalsPerAxis() {
        assertEquals(ConfidenceFactor.perAxis(0.95), ConfidenceFactor.joint(0.95, 1), 1e-6)
    }

    @Test
    fun joint_twoDimensions_matchesClosedForm() {
        assertEquals(Math.sqrt(-2.0 * Math.log(0.05)), ConfidenceFactor.joint(0.95, 2), 1e-6)
        assertEquals(2.4477, ConfidenceFactor.joint(0.95, 2), 1e-4)
    }

    @Test
    fun joint_threeDimensions_matchesTable() {
        assertEquals(2.7955, ConfidenceFactor.joint(0.95, 3), 1e-4)
    }

    @Test
    fun joint_roundTrip_returnsConfidence() {
        for (n in 1..5) {
            for (c in doubleArrayOf(0.5, 0.9, 0.95, 0.99)) {
                val k = ConfidenceFactor.joint(c, n)
                assertEquals(c, ChiSqDist.cdf(k * k, n.toDouble()), 1e-8)
            }
        }
    }

    @Test
    fun perAxis_invalidConfidence_throws() {
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.perAxis(0.0) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.perAxis(1.0) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.perAxis(-0.1) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.perAxis(Double.NaN) }
    }

    @Test
    fun joint_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.joint(0.0, 2) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.joint(1.0, 2) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.joint(0.95, 0) }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.joint(Double.NaN, 2) }
    }

    @Test
    fun perAxisConfidence_returnsExpectedProbabilities() {
        assertEquals(0.0, ConfidenceFactor.perAxisConfidence(0.0), 0.0)
        assertEquals(0.6826894921370859, ConfidenceFactor.perAxisConfidence(1.0), 1e-9)
        assertEquals(0.9544997361036416, ConfidenceFactor.perAxisConfidence(2.0), 1e-9)
        assertEquals(0.95, ConfidenceFactor.perAxisConfidence(ConfidenceFactor.perAxis(0.95)), 1e-8)
    }

    @Test
    fun jointConfidence_isTheInverseOfJoint() {
        for (n in 1..5) {
            for (c in doubleArrayOf(0.1, 0.5, 0.9, 0.95, 0.99)) {
                assertEquals(c, ConfidenceFactor.jointConfidence(ConfidenceFactor.joint(c, n), n), 1e-8)
            }
        }
    }

    @Test
    fun confidence_invalidArguments_throw() {
        for (k in doubleArrayOf(-0.1, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.perAxisConfidence(k) }
            assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.jointConfidence(k, 2) }
        }
        assertThrows(IllegalArgumentException::class.java) { ConfidenceFactor.jointConfidence(1.0, 0) }
    }
}
