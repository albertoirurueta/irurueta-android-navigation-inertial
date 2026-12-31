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

import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import com.irurueta.algebra.Matrix
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory

class PositionFixMeasurementTest {

    @Test
    fun defaults_are2DAndInvalid() {
        val m = PositionFixMeasurement()
        assertEquals(0L, m.timestampNs)
        assertEquals(0, m.sourceId)
        assertTrue(m.is2D)
        assertEquals(3, m.covariance.rows)
        assertEquals(3, m.covariance.columns)
        assertFalse(m.isValid())
    }

    @Test
    fun set_storesValuesAndCopiesCovariance() {
        val m = PositionFixMeasurement()
        m.set(10L, 3, 1.0, 2.0, 3.0, covarianceMatrix(*identity(4.0)))
        assertEquals(10L, m.timestampNs)
        assertEquals(3, m.sourceId)
        assertEquals(1.0, m.x, 0.0)
        assertEquals(2.0, m.y, 0.0)
        assertEquals(3.0, m.height, 0.0)
        assertFalse(m.is2D)
        assertArrayEquals(identity(4.0), m.covariance.toArray(false), 0.0)
        assertTrue(m.isValid())
    }

    @Test
    fun set_withMatrixCovariance_copiesItWithoutKeepingTheInstance() {
        val covariance = Matrix(3, 3)
        covariance.fromArray(doubleArrayOf(4.0, 0.5, 0.2, 0.5, 2.0, -0.3, 0.2, -0.3, 1.0), false)
        val m = PositionFixMeasurement()
        val storage = m.covariance
        m.set(10L, 3, 1.0, 2.0, 3.0, covariance)

        assertSame(storage, m.covariance)
        assertNotSame(covariance, m.covariance)
        assertEquals(0.5, m.covariance.getElementAt(0, 1), 0.0)
        assertEquals(-0.3, m.covariance.getElementAt(1, 2), 0.0)
        assertEquals(covariance, m.covariance)
        assertTrue(m.isValid())
    }

    @Test
    fun set_withHorizontalMatrixCovariance_fillsTheUpperLeftBlock() {
        val horizontal = Matrix(2, 2)
        horizontal.fromArray(doubleArrayOf(4.0, 0.5, 0.5, 2.0), false)
        val m = PositionFixMeasurement()
        m.set(1L, 1, 0.0, 0.0, 0.0, covarianceMatrix(*identity(9.0)))
        m.set(2L, 1, 1.0, 2.0, covariance = horizontal)

        assertArrayEquals(
            doubleArrayOf(4.0, 0.5, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.0),
            m.covariance.toArray(false),
            0.0
        )
        assertTrue(m.is2D)
        assertTrue(m.isValid())
    }

    @Test
    fun set_withMatrixOfWrongSize_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            PositionFixMeasurement().set(1L, 1, 0.0, 0.0, covariance = Matrix(4, 4))
        }
        assertThrows(IllegalArgumentException::class.java) {
            PositionFixMeasurement().set(1L, 1, 0.0, 0.0, covariance = Matrix(3, 2))
        }
    }

    @Test
    fun set_onAReusedInstance_replacesTheCovarianceOfThePreviousFix() {
        val m = PositionFixMeasurement()
        m.set(1L, 1, 0.0, 0.0, 0.0, covarianceMatrix(*identity(2.0)))
        val next = Matrix(3, 3)
        next.fromArray(identity(5.0), false)
        m.set(2L, 1, 5.0, 6.0, covariance = next)
        assertArrayEquals(identity(5.0), m.covariance.toArray(false), 0.0)
        assertTrue(m.is2D)
        assertTrue(m.isValid())
    }

    @Test
    fun copyFrom_copiesEverything() {
        val a = PositionFixMeasurement()
        a.set(7L, 2, 1.0, 2.0, 3.0, covarianceMatrix(*identity(9.0)))
        val b = PositionFixMeasurement()
        b.copyFrom(a)
        assertEquals(7L, b.timestampNs)
        assertEquals(2, b.sourceId)
        assertEquals(1.0, b.x, 0.0)
        assertEquals(2.0, b.y, 0.0)
        assertEquals(3.0, b.height, 0.0)
        assertArrayEquals(a.covariance.toArray(false), b.covariance.toArray(false), 0.0)
    }

    @Test
    fun profile_isZeroByDefaultAndSetResetsIt() {
        val m = PositionFixMeasurement()
        assertEquals(0, m.profile)
        m.set(1L, 1, 0.0, 0.0, covariance = covarianceMatrix(*identity(1.0)))
        m.setProfile(4)
        assertEquals(4, m.profile)
        m.set(2L, 1, 0.0, 0.0, covariance = covarianceMatrix(*identity(1.0)))
        assertEquals(0, m.profile)
    }

    @Test
    fun setProfile_whenNegative_throwsIllegalArgumentException() {
        val m = PositionFixMeasurement()
        m.setProfile(2)
        assertThrows(IllegalArgumentException::class.java) { m.setProfile(-1) }
        assertEquals(2, m.profile)
    }

    @Test
    fun copyFrom_copiesTheProfile() {
        val a = fix()
        a.setProfile(3)
        val b = PositionFixMeasurement()
        b.copyFrom(a)
        assertEquals(3, b.profile)
    }

    @Test
    fun isValid_nonFiniteValues_false() {
        assertFalse(fix(x = Double.NaN).isValid())
        assertFalse(fix(y = Double.POSITIVE_INFINITY).isValid())
        assertFalse(fix(height = Double.POSITIVE_INFINITY).isValid())
        val cov = identity(1.0)
        cov[1] = Double.NaN
        assertFalse(fix(cov = cov).isValid())
    }

    @Test
    fun isValid_diagonalNotPositive_false() {
        val cov = identity(1.0)
        cov[4] = 0.0
        assertFalse(fix(cov = cov).isValid())
        cov[4] = -1.0
        assertFalse(fix(cov = cov).isValid())
    }

    @Test
    fun isValid_notSymmetric_false() {
        val cov = identity(1.0)
        cov[1] = 0.5
        assertFalse(fix(cov = cov).isValid())
    }

    @Test
    fun isValid_notPositiveSemiDefinite_false() {
        val cov = identity(1.0)
        cov[1] = 2.0
        cov[3] = 2.0
        assertFalse(fix(cov = cov).isValid())
    }

    @Test
    fun isValid_3dNotPsdThoughMinorsPositive_false() {
        // all 2x2 minors are PSD but the determinant is negative
        val c = 0.9
        val cov = doubleArrayOf(1.0, c, -c, c, 1.0, c, -c, c, 1.0)
        assertFalse(fix(height = 0.0, cov = cov).isValid())
    }

    @Test
    fun isValid_2dIgnoresThirdRowAndColumn() {
        val cov = identity(1.0)
        cov[8] = -5.0
        assertTrue(fix(cov = cov).isValid())
        assertFalse(fix(height = 0.0, cov = cov).isValid())
    }

    @Test
    fun isValid_singularButPsd_true() {
        val cov = doubleArrayOf(1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        assertTrue(fix(cov = cov).isValid())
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
        val m = PositionFixMeasurement()
        m.set(1L, 1, 0.0, 0.0, 0.0, covarianceMatrix(*identity(2.0)))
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

    private fun fix(
        x: Double = 0.0,
        y: Double = 0.0,
        height: Double = Double.NaN,
        cov: DoubleArray = identity(1.0)
    ): PositionFixMeasurement {
        val m = PositionFixMeasurement()
        m.set(1L, 1, x, y, height, covarianceMatrix(*cov))
        return m
    }

    private fun identity(s: Double) = doubleArrayOf(s, 0.0, 0.0, 0.0, s, 0.0, 0.0, 0.0, s)
}
