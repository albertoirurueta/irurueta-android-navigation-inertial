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

package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class MetricsTest {

    private fun rotZ(angle: Double) = Quaternion(cos(angle / 2), 0.0, 0.0, sin(angle / 2))

    @Test
    fun headingErrorRad_pureYaw_returnsSignedDifference() {
        assertEquals(0.5, Metrics.headingErrorRad(rotZ(0.6), rotZ(0.1)), 1e-12)
        assertEquals(-0.5, Metrics.headingErrorRad(rotZ(0.1), rotZ(0.6)), 1e-12)
        assertEquals(0.0, Metrics.headingErrorRad(rotZ(0.3), rotZ(0.3)), 1e-12)
    }

    @Test
    fun headingErrorRad_wrapsAndIgnoresSignFlip() {
        // 3.0 rad - (-3.0 rad) = 6 rad wraps to 6 - 2 * PI
        assertEquals(6.0 - 2.0 * PI, Metrics.headingErrorRad(rotZ(3.0), rotZ(-3.0)), 1e-12)
        val q = rotZ(1.2)
        val flipped = Quaternion(-q.a, -q.b, -q.c, -q.d)
        assertEquals(0.0, Metrics.headingErrorRad(q, flipped), 1e-12)
    }

    @Test
    fun headingErrorRad_withTilt_isTheDriftAboutTheVertical() {
        // a tilted attitude with an added world yaw drift gives exactly that drift
        val tilt = Quaternion(cos(0.2), sin(0.2), 0.0, 0.0)
        val drift = 0.05
        val estimated = Quaternion()
        Quaternion.product(rotZ(drift), tilt, estimated)

        assertEquals(drift, Metrics.headingErrorRad(estimated, tilt), 1e-12)
    }

    @Test
    fun attitudeErrorRad_identical_returnsZero() {
        assertEquals(0.0, Metrics.attitudeErrorRad(rotZ(0.3), rotZ(0.3)), 1e-12)
    }

    @Test
    fun attitudeErrorRad_knownAngle_returnsAngle() {
        assertEquals(0.5, Metrics.attitudeErrorRad(rotZ(0.1), rotZ(0.6)), 1e-12)
        assertEquals(0.5, Metrics.attitudeErrorRad(rotZ(0.6), rotZ(0.1)), 1e-12)
    }

    @Test
    fun attitudeErrorRad_signFlip_returnsZero() {
        val q = rotZ(1.2)
        val flipped = Quaternion(-q.a, -q.b, -q.c, -q.d)
        assertEquals(0.0, Metrics.attitudeErrorRad(q, flipped), 1e-12)
    }

    @Test
    fun attitudeErrorRad_halfTurn_returnsPi() {
        assertEquals(PI, Metrics.attitudeErrorRad(rotZ(0.0), rotZ(PI)), 1e-12)
    }

    @Test
    fun attitudeErrorRad_smallAngle_isPrecise() {
        assertEquals(1e-9, Metrics.attitudeErrorRad(rotZ(0.0), rotZ(1e-9)), 1e-15)
    }

    @Test
    fun positionError_returnsDistance() {
        assertEquals(
            5.0,
            Metrics.positionError(doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(4.0, 6.0, 3.0)),
            1e-12
        )
    }

    @Test
    fun positionError_differentSizes_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.positionError(doubleArrayOf(1.0), doubleArrayOf(1.0, 2.0))
        }
    }

    @Test
    fun convergenceTimeSeconds_stepResponse_returnsStepTime() {
        val n = 100
        val ts = LongArray(n) { it * 100_000_000L } // 10 Hz
        val errors = DoubleArray(n) { if (it < 30) 1.0 else 0.001 }
        val t = Metrics.convergenceTimeSeconds(errors, ts, 0.01, 1.0)
        assertNotNull(t)
        assertEquals(3.0, t!!, 1e-9)
    }

    @Test
    fun convergenceTimeSeconds_relapseResetsHold() {
        val ts = LongArray(10) { it * 1_000_000_000L }
        val errors = doubleArrayOf(1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        assertEquals(4.0, Metrics.convergenceTimeSeconds(errors, ts, 0.5, 2.0)!!, 1e-9)
    }

    @Test
    fun convergenceTimeSeconds_neverConverges_returnsNull() {
        val ts = LongArray(10) { it * 1_000_000_000L }
        assertNull(Metrics.convergenceTimeSeconds(DoubleArray(10) { 1.0 }, ts, 0.5, 1.0))
    }

    @Test
    fun convergenceTimeSeconds_tooShortHold_returnsNull() {
        val ts = LongArray(3) { it * 1_000_000_000L }
        assertNull(Metrics.convergenceTimeSeconds(doubleArrayOf(1.0, 0.0, 0.0), ts, 0.5, 5.0))
    }

    @Test
    fun convergenceTimeSeconds_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.convergenceTimeSeconds(DoubleArray(2), LongArray(3), 1.0, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.convergenceTimeSeconds(DoubleArray(2), LongArray(2), 1.0, -1.0)
        }
    }

    @Test
    fun noiseAtRest_constant_returnsZero() {
        assertEquals(0.0, Metrics.noiseAtRest(DoubleArray(50) { 9.80665 }), 1e-12)
    }

    @Test
    fun noiseAtRest_knownSeries_returnsStandardDeviation() {
        assertEquals(1.0, Metrics.noiseAtRest(doubleArrayOf(1.0, 3.0)), 1e-12)
        assertEquals(0.0, Metrics.noiseAtRest(DoubleArray(0)), 0.0)
    }

    @Test
    fun rmse_returnsRootMeanSquare() {
        assertEquals(sqrt(12.5), Metrics.rmse(doubleArrayOf(3.0, -4.0)), 1e-12)
        assertEquals(0.0, Metrics.rmse(DoubleArray(0)), 0.0)
    }

    @Test
    fun maxError_returnsMaxAbs() {
        assertEquals(4.0, Metrics.maxError(doubleArrayOf(3.0, -4.0, 1.0)), 0.0)
        assertEquals(0.0, Metrics.maxError(DoubleArray(0)), 0.0)
    }
}
