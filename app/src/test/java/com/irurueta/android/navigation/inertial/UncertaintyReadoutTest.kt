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

package com.irurueta.android.navigation.inertial

import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * Tests of [UncertaintyReadout] with synthetic covariances whose ellipse is known.
 */
class UncertaintyReadoutTest {

    @Test
    fun headingAccuracyDegrees_validValue_isConvertedToDegrees() {
        val degrees = UncertaintyReadout.headingAccuracyDegrees(0.1f)

        assertNotNull(degrees)
        assertEquals(Math.toDegrees(0.1f.toDouble()), requireNotNull(degrees), 1e-12)
        assertEquals(0.0, requireNotNull(UncertaintyReadout.headingAccuracyDegrees(0.0f)), 0.0)
    }

    @Test
    fun headingAccuracyDegrees_unavailableOrMissing_isNull() {
        // Android reports -1 when it cannot estimate the heading accuracy
        assertNull(UncertaintyReadout.headingAccuracyDegrees(-1.0f))
        assertNull(UncertaintyReadout.headingAccuracyDegrees(-0.5f))
        assertNull(UncertaintyReadout.headingAccuracyDegrees(Float.NaN))
        assertNull(UncertaintyReadout.headingAccuracyDegrees(Float.POSITIVE_INFINITY))
        assertNull(UncertaintyReadout.headingAccuracyDegrees(null))
    }

    @Test
    fun horizontalSemiAxes_diagonalCovariance_isFactorTimesStandardDeviations() {
        // north variance 4e-4 m² (σ = 2 cm), east variance 1e-4 m² (σ = 1 cm)
        val covariance = covariance(4e-4, 0.0, 0.0, 1e-4, 9e-4)

        val axes = UncertaintyReadout.horizontalSemiAxes(covariance, FACTOR)

        assertNotNull(axes)
        assertEquals(FACTOR * 0.02, axes!![0], TOLERANCE)
        assertEquals(FACTOR * 0.01, axes[1], TOLERANCE)
    }

    @Test
    fun horizontalSemiAxes_correlatedCovariance_usesEigenvalues() {
        // variances 2.5e-4 and 2.5e-4 with covariance 1.5e-4: eigenvalues 4e-4 and 1e-4
        val covariance = covariance(2.5e-4, 1.5e-4, 1.5e-4, 2.5e-4, 1e-4)

        val axes = UncertaintyReadout.horizontalSemiAxes(covariance, FACTOR)

        assertNotNull(axes)
        assertEquals(FACTOR * 0.02, axes!![0], TOLERANCE)
        assertEquals(FACTOR * 0.01, axes[1], TOLERANCE)
    }

    @Test
    fun horizontalSemiAxes_geodeticFrame_isNull() {
        val covariance = covariance(4e-4, 0.0, 0.0, 1e-4, 9e-4)
        covariance.frame = PositionFrame.GEODETIC

        assertNull(UncertaintyReadout.horizontalSemiAxes(covariance, FACTOR))
    }

    @Test
    fun horizontalSemiAxes_degenerateBlock_isNull() {
        val covariance = covariance(0.0, 0.0, 0.0, 0.0, 1e-4)

        assertNull(UncertaintyReadout.horizontalSemiAxes(covariance, FACTOR))
    }

    private fun covariance(
        nn: Double,
        ne: Double,
        en: Double,
        ee: Double,
        dd: Double
    ): PositionCovariance {
        val result = PositionCovariance()
        result.set(doubleArrayOf(nn, ne, 0.0, en, ee, 0.0, 0.0, 0.0, dd), PositionFrame.LOCAL_NED)
        return result
    }

    private companion object {
        const val FACTOR = 2.4477
        const val TOLERANCE = 1e-9
    }
}
