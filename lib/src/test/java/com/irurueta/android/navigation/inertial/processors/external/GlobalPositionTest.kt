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

import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class GlobalPositionTest {

    @Test
    fun constructor_setsDefaultValues() {
        assertDefaults(GlobalPosition())
    }

    @Test
    fun degrees_areComputedFromRadians() {
        val result = GlobalPosition()

        result.latitudeRadians = Math.PI / 4.0
        result.longitudeRadians = -Math.PI / 2.0

        assertEquals(45.0, result.latitudeDegrees, TOLERANCE)
        assertEquals(-90.0, result.longitudeDegrees, TOLERANCE)
    }

    @Test
    fun copyFrom_copiesEveryValueIntoOwnStorage() {
        val other = filledResult()
        val result = GlobalPosition()
        val covarianceNed = result.covarianceNed
        val covarianceEcef = result.covarianceEcef

        result.copyFrom(other)
        other.covarianceNed.covariance[0] = -1.0
        other.covarianceEcef.covariance[0] = -1.0

        assertEquals(TIMESTAMP_NS, result.timestampNs)
        assertEquals(0.5, result.latitudeRadians, 0.0)
        assertEquals(-0.25, result.longitudeRadians, 0.0)
        assertEquals(12.0, result.heightMeters, 0.0)
        assertEquals(1.0, result.x, 0.0)
        assertEquals(2.0, result.y, 0.0)
        assertEquals(3.0, result.z, 0.0)
        assertSame(covarianceNed, result.covarianceNed)
        assertSame(covarianceEcef, result.covarianceEcef)
        assertArrayEquals(COVARIANCE_NED, result.covarianceNed.covariance, 0.0)
        assertArrayEquals(COVARIANCE_ECEF, result.covarianceEcef.covariance, 0.0)
        assertEquals(PositionFrame.LOCAL_NED, result.covarianceNed.frame)
        assertEquals(PositionFrame.ECEF, result.covarianceEcef.frame)
        assertTrue(result.hasCovariance)
    }

    @Test
    fun reset_restoresDefaultValues() {
        val result = filledResult()
        val covarianceNed = result.covarianceNed
        val covarianceEcef = result.covarianceEcef
        // frames changed by the caller are restored as well
        result.covarianceNed.frame = PositionFrame.MAP
        result.covarianceEcef.frame = PositionFrame.MAP

        result.reset()

        assertDefaults(result)
        assertSame(covarianceNed, result.covarianceNed)
        assertSame(covarianceEcef, result.covarianceEcef)
    }

    /**
     * Asserts that a result has every default value.
     *
     * @param result result to check.
     */
    private fun assertDefaults(result: GlobalPosition) {
        assertEquals(0L, result.timestampNs)
        assertEquals(0.0, result.latitudeRadians, 0.0)
        assertEquals(0.0, result.longitudeRadians, 0.0)
        assertEquals(0.0, result.latitudeDegrees, 0.0)
        assertEquals(0.0, result.longitudeDegrees, 0.0)
        assertEquals(0.0, result.heightMeters, 0.0)
        assertEquals(0.0, result.x, 0.0)
        assertEquals(0.0, result.y, 0.0)
        assertEquals(0.0, result.z, 0.0)
        assertArrayEquals(DoubleArray(9), result.covarianceNed.covariance, 0.0)
        assertArrayEquals(DoubleArray(9), result.covarianceEcef.covariance, 0.0)
        assertEquals(PositionFrame.LOCAL_NED, result.covarianceNed.frame)
        assertEquals(PositionFrame.ECEF, result.covarianceEcef.frame)
        assertFalse(result.hasCovariance)
    }

    /**
     * Creates a result with every value different from its default.
     *
     * @return the result.
     */
    private fun filledResult(): GlobalPosition {
        val result = GlobalPosition()
        result.timestampNs = TIMESTAMP_NS
        result.latitudeRadians = 0.5
        result.longitudeRadians = -0.25
        result.heightMeters = 12.0
        result.x = 1.0
        result.y = 2.0
        result.z = 3.0
        result.covarianceNed.set(COVARIANCE_NED, PositionFrame.LOCAL_NED)
        result.covarianceEcef.set(COVARIANCE_ECEF, PositionFrame.ECEF)
        result.hasCovariance = true
        return result
    }

    private companion object {
        /**
         * Timestamp of the filled result, in nanoseconds.
         */
        const val TIMESTAMP_NS = 123_456_789L

        /**
         * Tolerance of the conversions to degrees.
         */
        const val TOLERANCE = 1e-12

        /**
         * Row-major 3x3 covariance of the filled result in NED axes, in m².
         */
        val COVARIANCE_NED = doubleArrayOf(1.0, 0.25, -0.5, 0.25, 2.0, 0.125, -0.5, 0.125, 4.0)

        /**
         * Row-major 3x3 covariance of the filled result in ECEF axes, in m².
         */
        val COVARIANCE_ECEF = doubleArrayOf(5.0, 0.5, -1.0, 0.5, 6.0, 0.75, -1.0, 0.75, 7.0)
    }
}
