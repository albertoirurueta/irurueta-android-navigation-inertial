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

import com.irurueta.algebra.Matrix
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory

class RangeMeasurementTest {

    @Test
    fun defaults() {
        val m = RangeMeasurement()
        assertEquals(0L, m.timestampNs)
        assertEquals(0, m.sourceId)
        assertTrue(m.is2D)
        assertArrayEquals(DoubleArray(9), m.pointCovariance.toArray(false), 0.0)
        assertEquals(0, m.numAttemptedMeasurements)
        assertEquals(0, m.numSuccessfulMeasurements)
        assertFalse(m.isValid())
    }

    @Test
    fun setQuality_storesValues_andCopyFromKeepsThem() {
        val a = range()
        a.setQuality(8, 6)
        assertEquals(8, a.numAttemptedMeasurements)
        assertEquals(6, a.numSuccessfulMeasurements)

        val b = RangeMeasurement()
        b.copyFrom(a)

        assertEquals(8, b.numAttemptedMeasurements)
        assertEquals(6, b.numSuccessfulMeasurements)
    }

    @Test
    fun set_resetsQualityToUnknown() {
        val m = range()
        m.setQuality(8, 6)

        m.set(2L, 1, 2.0, 0.1, 0.0, 0.0)

        assertEquals(0, m.numAttemptedMeasurements)
        assertEquals(0, m.numSuccessfulMeasurements)
    }

    @Test
    fun setQuality_whenInvalid_throwsIllegalArgumentException() {
        val m = range()
        assertThrows(IllegalArgumentException::class.java) { m.setQuality(-1, 0) }
        assertThrows(IllegalArgumentException::class.java) { m.setQuality(4, -1) }
        assertThrows(IllegalArgumentException::class.java) { m.setQuality(4, 5) }
        // unknown attempted count accepts any successful count
        m.setQuality(0, 5)
        assertEquals(5, m.numSuccessfulMeasurements)
    }

    @Test
    fun set_storesValues_andExactPointByDefault() {
        val m = RangeMeasurement()
        m.set(5L, 4, 3.5, 0.2, 1.0, 2.0)
        assertEquals(5L, m.timestampNs)
        assertEquals(4, m.sourceId)
        assertEquals(3.5, m.rangeMeters, 0.0)
        assertEquals(0.2, m.rangeStandardDeviation, 0.0)
        assertEquals(1.0, m.x, 0.0)
        assertEquals(2.0, m.y, 0.0)
        assertTrue(m.is2D)
        assertTrue(m.isValid())
    }

    @Test
    fun set_withoutCovarianceResetsToZeros() {
        val m = RangeMeasurement()
        m.set(1L, 1, 1.0, 0.1, 0.0, 0.0, 0.0, covarianceMatrix(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
        m.set(2L, 1, 1.0, 0.1, 0.0, 0.0)
        assertArrayEquals(DoubleArray(9), m.pointCovariance.toArray(false), 0.0)
    }

    @Test
    fun set_withMatrixCovariance_copiesIt() {
        val covariance = Matrix(3, 3)
        covariance.fromArray(doubleArrayOf(1.0, 0.1, 0.0, 0.1, 2.0, 0.0, 0.0, 0.0, 3.0), false)
        val horizontal = Matrix(2, 2)
        horizontal.fromArray(doubleArrayOf(1.0, 0.1, 0.1, 2.0), false)
        val m = RangeMeasurement()

        m.set(1L, 1, 1.0, 0.1, 0.0, 0.0, 0.0, covariance)
        assertEquals(covariance, m.pointCovariance)
        assertTrue(m.isValid())

        m.set(1L, 1, 1.0, 0.1, 0.0, 0.0, pointCovariance = horizontal)
        assertArrayEquals(
            doubleArrayOf(1.0, 0.1, 0.0, 0.1, 2.0, 0.0, 0.0, 0.0, 0.0),
            m.pointCovariance.toArray(false),
            0.0
        )
        assertThrows(IllegalArgumentException::class.java) {
            m.set(1L, 1, 1.0, 0.1, 0.0, 0.0, pointCovariance = Matrix(4, 4))
        }
    }

    @Test
    fun copyFrom_copiesEverything() {
        val a = RangeMeasurement()
        a.set(5L, 4, 3.5, 0.2, 1.0, 2.0, 3.0, covarianceMatrix(1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0))
        val b = RangeMeasurement()
        b.copyFrom(a)
        assertEquals(5L, b.timestampNs)
        assertEquals(4, b.sourceId)
        assertEquals(3.5, b.rangeMeters, 0.0)
        assertEquals(0.2, b.rangeStandardDeviation, 0.0)
        assertEquals(3.0, b.height, 0.0)
        assertArrayEquals(
            a.pointCovariance.toArray(false), b.pointCovariance.toArray(false), 0.0
        )
    }

    @Test
    fun isValid_rangeAndDeviationChecks() {
        assertFalse(range(r = -1.0).isValid())
        assertFalse(range(r = Double.NaN).isValid())
        assertTrue(range(r = 0.0).isValid())
        assertFalse(range(sd = 0.0).isValid())
        assertFalse(range(sd = Double.POSITIVE_INFINITY).isValid())
        assertFalse(range(x = Double.NaN).isValid())
        assertFalse(range(h = Double.POSITIVE_INFINITY).isValid())
    }

    @Test
    fun isValid_pointCovariance() {
        val bad = doubleArrayOf(1.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 0.0)
        assertFalse(range(cov = bad).isValid())
        val asym = doubleArrayOf(1.0, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0)
        assertFalse(range(cov = asym).isValid())
        val neg = doubleArrayOf(-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0)
        assertFalse(range(cov = neg).isValid())
        val nan = DoubleArray(9)
        nan[0] = Double.NaN
        assertFalse(range(cov = nan).isValid())
        // 2D ignores the third row and column, 3D does not
        val third = DoubleArray(9)
        third[8] = -1.0
        assertTrue(range(cov = third).isValid())
        assertFalse(range(h = 0.0, cov = third).isValid())
    }

    @Test
    fun isValid_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val m = RangeMeasurement()
        val cov = covarianceMatrix(2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0)
        m.set(1L, 1, 5.0, 1.0, 0.0, 0.0, 0.0, cov)
        var valid = true
        val run = {
            for (i in 0 until 10_000) {
                valid = m.isValid() && valid
            }
        }
        run()

        val reference = minAllocatedBytes { }
        assertEquals(reference, minAllocatedBytes { run() })
        assertTrue(valid)
    }

    private fun range(
        r: Double = 2.0,
        sd: Double = 0.1,
        x: Double = 0.0,
        h: Double = Double.NaN,
        cov: DoubleArray = DoubleArray(9)
    ): RangeMeasurement {
        val m = RangeMeasurement()
        m.set(1L, 1, r, sd, x, 0.0, h, covarianceMatrix(*cov))
        return m
    }
}
