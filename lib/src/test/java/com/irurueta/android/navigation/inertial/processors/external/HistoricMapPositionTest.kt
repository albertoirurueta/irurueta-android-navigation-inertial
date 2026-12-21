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

import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition.HistoricCovarianceSource
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test

class HistoricMapPositionTest {

    @Test
    fun constructor_setsDefaultValues() {
        val result = HistoricMapPosition()

        assertEquals(0L, result.timestampNs)
        assertEquals(3, HistoricMapPosition.POSITION_SIZE)
        assertEquals(HistoricMapPosition.POSITION_SIZE, result.position.size)
        assertArrayEquals(DoubleArray(3), result.position, 0.0)
        assertEquals(PositionFrame.MAP, result.covariance.frame)
        assertArrayEquals(DoubleArray(9), result.covariance.covariance, 0.0)
        assertEquals(HistoricCovarianceSource.NONE, result.covarianceSource)
        assertFalse(result.hasCovariance)
    }

    @Test
    fun hasCovariance_followsCovarianceSource() {
        val result = HistoricMapPosition()

        result.covarianceSource = HistoricCovarianceSource.CURRENT
        assertTrue(result.hasCovariance)

        result.covarianceSource = HistoricCovarianceSource.NONE
        assertFalse(result.hasCovariance)
    }

    @Test
    fun copyFrom_copiesEveryValue() {
        val other = filledResult()
        val result = HistoricMapPosition()

        result.copyFrom(other)

        assertEquals(TIMESTAMP_NS, result.timestampNs)
        assertArrayEquals(POSITION, result.position, 0.0)
        assertArrayEquals(COVARIANCE, result.covariance.covariance, 0.0)
        assertEquals(PositionFrame.MAP, result.covariance.frame)
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
        assertTrue(result.hasCovariance)
    }

    @Test
    fun copyFrom_copiesValuesNotReferences() {
        val other = filledResult()
        val result = HistoricMapPosition()
        val position = result.position
        val covariance = result.covariance
        val covarianceValues = result.covariance.covariance

        result.copyFrom(other)

        // the storage of the result is reused, not replaced by that of the source
        assertSame(position, result.position)
        assertSame(covariance, result.covariance)
        assertSame(covarianceValues, result.covariance.covariance)
        assertNotSame(other.position, result.position)
        assertNotSame(other.covariance, result.covariance)
        assertNotSame(other.covariance.covariance, result.covariance.covariance)

        // so a later change of the source is not seen
        other.timestampNs = 0L
        other.position[0] = -1.0
        other.covariance.covariance[0] = -1.0
        other.covarianceSource = HistoricCovarianceSource.NONE
        assertEquals(TIMESTAMP_NS, result.timestampNs)
        assertEquals(POSITION[0], result.position[0], 0.0)
        assertEquals(COVARIANCE[0], result.covariance.covariance[0], 0.0)
        assertEquals(HistoricCovarianceSource.CURRENT, result.covarianceSource)
    }

    @Test
    fun copyFrom_whenSourceHasNoCovariance_clearsTheCovariance() {
        val result = filledResult()
        val other = HistoricMapPosition()

        result.copyFrom(other)

        assertEquals(0L, result.timestampNs)
        assertArrayEquals(DoubleArray(3), result.position, 0.0)
        assertArrayEquals(DoubleArray(9), result.covariance.covariance, 0.0)
        assertEquals(HistoricCovarianceSource.NONE, result.covarianceSource)
        assertFalse(result.hasCovariance)
    }

    @Test
    fun reset_restoresDefaultValues() {
        val result = filledResult()
        val position = result.position
        val covariance = result.covariance
        val covarianceValues = result.covariance.covariance
        // a frame changed by the caller is restored as well
        result.covariance.frame = PositionFrame.LOCAL_NED

        result.reset()

        assertEquals(0L, result.timestampNs)
        assertArrayEquals(DoubleArray(3), result.position, 0.0)
        assertArrayEquals(DoubleArray(9), result.covariance.covariance, 0.0)
        assertEquals(PositionFrame.MAP, result.covariance.frame)
        assertEquals(HistoricCovarianceSource.NONE, result.covarianceSource)
        assertFalse(result.hasCovariance)
        assertSame(position, result.position)
        assertSame(covariance, result.covariance)
        assertSame(covarianceValues, result.covariance.covariance)
    }

    @Test
    fun historicCovarianceSource_hasExpectedElementsInOrder() {
        assertEquals(
            listOf(
                HistoricCovarianceSource.NONE,
                HistoricCovarianceSource.CURRENT
            ),
            HistoricCovarianceSource.entries.toList()
        )
    }

    /**
     * Creates a result with every value different from its default.
     *
     * @return the result.
     */
    private fun filledResult(): HistoricMapPosition {
        val result = HistoricMapPosition()
        result.timestampNs = TIMESTAMP_NS
        POSITION.copyInto(result.position)
        result.covariance.set(COVARIANCE, PositionFrame.MAP)
        result.covarianceSource = HistoricCovarianceSource.CURRENT
        return result
    }

    private companion object {
        /**
         * Timestamp of the filled result, in nanoseconds.
         */
        const val TIMESTAMP_NS = 123_456_789L

        /**
         * Map position `(x, y, height)` of the filled result, in meters.
         */
        val POSITION = doubleArrayOf(1.0, -2.0, 3.0)

        /**
         * Row-major 3x3 covariance of the filled result in the map axes, in m².
         */
        val COVARIANCE = doubleArrayOf(1.0, 0.25, -0.5, 0.25, 2.0, 0.125, -0.5, 0.125, 4.0)
    }
}
