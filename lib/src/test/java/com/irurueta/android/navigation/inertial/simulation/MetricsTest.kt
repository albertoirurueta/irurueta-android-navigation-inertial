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
import com.irurueta.statistics.ChiSqDist
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

class MetricsTest {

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
    fun angleDifferenceRad_returnsSignedDifference() {
        assertEquals(0.5, Metrics.angleDifferenceRad(0.6, 0.1), 1e-12)
        assertEquals(-0.5, Metrics.angleDifferenceRad(0.1, 0.6), 1e-12)
        assertEquals(0.0, Metrics.angleDifferenceRad(0.3, 0.3), 0.0)
    }

    @Test
    fun angleDifferenceRad_wrapsAtPi() {
        // 179° against -179°: 358° wraps to -2°, and the opposite way to +2°
        val a = Math.toRadians(179.0)
        assertEquals(Math.toRadians(-2.0), Metrics.angleDifferenceRad(a, -a), 1e-12)
        assertEquals(Math.toRadians(2.0), Metrics.angleDifferenceRad(-a, a), 1e-12)
        // half a turn is reported as +PI whatever its sign: the range is (-PI, PI]
        assertEquals(PI, Metrics.angleDifferenceRad(PI, 0.0), 0.0)
        assertEquals(PI, Metrics.angleDifferenceRad(0.0, PI), 0.0)
        assertEquals(PI, Metrics.angleDifferenceRad(-PI, 0.0), 0.0)
        // angles out of (-PI, PI] are reduced: 0.25 + 3 turns against -2 turns
        assertEquals(
            0.25,
            Metrics.angleDifferenceRad(0.25 + 6.0 * PI, -4.0 * PI),
            1e-12
        )
        assertEquals(-0.25, Metrics.angleDifferenceRad(-0.25 - 6.0 * PI, 4.0 * PI), 1e-12)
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
    fun horizontalError_usesTheFirstTwoComponents() {
        // (3, 4) horizontally; the 100 m of height difference is ignored
        assertEquals(
            5.0,
            Metrics.horizontalError(doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(4.0, 6.0, 103.0)),
            1e-12
        )
        assertEquals(
            5.0,
            Metrics.horizontalError(doubleArrayOf(4.0, 6.0), doubleArrayOf(1.0, 2.0)),
            1e-12
        )
        assertEquals(
            0.0,
            Metrics.horizontalError(doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(1.0, 2.0, -3.0)),
            0.0
        )
    }

    @Test
    fun horizontalError_invalidSizes_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.horizontalError(doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 2.0, 3.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.horizontalError(doubleArrayOf(1.0), doubleArrayOf(1.0))
        }
    }

    @Test
    fun verticalError_returnsSignedThirdComponent() {
        // the horizontal difference is ignored and the sign is estimated minus truth
        assertEquals(
            -0.5,
            Metrics.verticalError(doubleArrayOf(10.0, 20.0, 1.0), doubleArrayOf(0.0, 0.0, 1.5)),
            1e-12
        )
        assertEquals(
            0.5,
            Metrics.verticalError(doubleArrayOf(0.0, 0.0, 1.5), doubleArrayOf(10.0, 20.0, 1.0)),
            1e-12
        )
    }

    @Test
    fun verticalError_invalidSizes_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.verticalError(doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(1.0, 2.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.verticalError(doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 2.0))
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

    @Test
    fun percentile_ofOneToHundred_interpolatesBetweenOrderStatistics() {
        // shuffled on purpose: the result must not depend on the order
        val errors = DoubleArray(100) { ((it * 37) % 100 + 1).toDouble() }
        val copy = errors.copyOf()

        // rank h = fraction * 99: 0.95 -> 94.05, between the values 95 and 96
        assertEquals(95.05, Metrics.percentile(errors, 0.95), 1e-9)
        assertEquals(50.5, Metrics.percentile(errors, 0.5), 1e-9)
        assertEquals(25.75, Metrics.percentile(errors, 0.25), 1e-9)
        assertEquals(1.0, Metrics.percentile(errors, 0.0), 0.0)
        assertEquals(100.0, Metrics.percentile(errors, 1.0), 0.0)
        // the input is not sorted in place
        assertArrayEquals(copy, errors, 0.0)
    }

    @Test
    fun percentile_smallSeries() {
        assertEquals(0.0, Metrics.percentile(DoubleArray(0), 0.95), 0.0)
        assertEquals(7.0, Metrics.percentile(doubleArrayOf(7.0), 0.95), 0.0)
        // two values: plain linear interpolation, and signed values are used as given
        assertEquals(-1.0 + 0.95 * 4.0, Metrics.percentile(doubleArrayOf(3.0, -1.0), 0.95), 1e-12)
        // odd count: the median is the central value
        assertEquals(2.0, Metrics.percentile(doubleArrayOf(10.0, 2.0, 1.0), 0.5), 0.0)
    }

    @Test
    fun percentile_invalidFraction_throws() {
        val errors = doubleArrayOf(1.0, 2.0)
        assertThrows(IllegalArgumentException::class.java) { Metrics.percentile(errors, -0.01) }
        assertThrows(IllegalArgumentException::class.java) { Metrics.percentile(errors, 1.01) }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.percentile(errors, Double.NaN)
        }
        // the fraction is validated for an empty series too
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.percentile(DoubleArray(0), 2.0)
        }
    }

    @Test
    fun nees_diagonalCovariance_isTheSumOfSquaredNormalizedErrors() {
        // 1² / 1 + 2² / 4 = 2
        assertEquals(
            2.0,
            Metrics.nees(doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 0.0, 0.0, 4.0)),
            1e-12
        )
        // 1² / 1 + 2² / 4 + 3² / 9 = 3
        assertEquals(
            3.0,
            Metrics.nees(
                doubleArrayOf(1.0, -2.0, 3.0),
                doubleArrayOf(1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0)
            ),
            1e-12
        )
        assertEquals(
            0.0,
            Metrics.nees(doubleArrayOf(0.0, 0.0), doubleArrayOf(1.0, 0.0, 0.0, 4.0)),
            0.0
        )
    }

    @Test
    fun nees_correlatedCovariance_usesTheFullInverse() {
        // P = [2 1; 1 2], P⁻¹ = [2 -1; -1 2] / 3, e = (1, 0) -> 2 / 3; e = (1, 1) -> 2 / 3;
        // e = (1, -1) -> 2 (along the short axis of the ellipse)
        val p = doubleArrayOf(2.0, 1.0, 1.0, 2.0)
        assertEquals(2.0 / 3.0, Metrics.nees(doubleArrayOf(1.0, 0.0), p), 1e-12)
        assertEquals(2.0 / 3.0, Metrics.nees(doubleArrayOf(1.0, 1.0), p), 1e-12)
        assertEquals(2.0, Metrics.nees(doubleArrayOf(1.0, -1.0), p), 1e-12)

        // P = L·Lᵀ and e = L·z give eᵀ P⁻¹ e = zᵀ z, here z = (1, -2, 0.5) -> 5.25
        assertEquals(
            5.25,
            Metrics.nees(multiply(CHOLESKY_3D, doubleArrayOf(1.0, -2.0, 0.5)), COVARIANCE_3D),
            1e-9
        )
    }

    @Test
    fun nees_invalidArguments_throw() {
        // covariance size does not match the error
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(doubleArrayOf(1.0, 2.0), DoubleArray(9) { if (it % 4 == 0) 1.0 else 0.0 })
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(doubleArrayOf(1.0, 2.0, 3.0), doubleArrayOf(1.0, 0.0, 0.0, 1.0))
        }
        // unsupported dimensions
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(doubleArrayOf(1.0), doubleArrayOf(1.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(DoubleArray(4), DoubleArray(16) { if (it % 5 == 0) 1.0 else 0.0 })
        }
        // singular covariances
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(doubleArrayOf(1.0, 2.0), doubleArrayOf(1.0, 2.0, 2.0, 4.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.nees(doubleArrayOf(1.0, 2.0, 3.0), DoubleArray(9))
        }
    }

    @Test
    fun averageNeesBounds_matchTabulatedChiSquareValues() {
        // one sample of dimension 2: the 2.5% and 97.5% quantiles of chi-square with 2 degrees
        // of freedom, 0.0506356 and 7.377759
        val single = Metrics.averageNeesBounds(2, 1)
        assertEquals(0.0506356, single.start, 1e-6)
        assertEquals(7.377759, single.endInclusive, 1e-5)

        // 5 samples of dimension 2: 10 degrees of freedom, 3.246973 and 20.483177, over 5
        val five = Metrics.averageNeesBounds(2, 5, 0.95)
        assertEquals(3.246973 / 5.0, five.start, 1e-6)
        assertEquals(20.483177 / 5.0, five.endInclusive, 1e-5)

        // 90% with one sample of dimension 3: the 5% and 95% quantiles, 0.351846 and 7.814728
        val ninety = Metrics.averageNeesBounds(3, 1, 0.90)
        assertEquals(0.351846, ninety.start, 1e-6)
        assertEquals(7.814728, ninety.endInclusive, 1e-5)

        // 30 samples of dimension 2: 60 degrees of freedom, 40.4817 and 83.2977, over 30
        val thirty = Metrics.averageNeesBounds(2, 30)
        assertEquals(40.4817 / 30.0, thirty.start, 1e-5)
        assertEquals(83.2977 / 30.0, thirty.endInclusive, 1e-5)

        // 100 samples of dimension 2: 200 degrees of freedom, 162.728 and 241.058, over 100
        // (the upstream quantile switches to a quadrature from 200 degrees of freedom on)
        val hundred = Metrics.averageNeesBounds(2, 100)
        assertEquals(162.728 / 100.0, hundred.start, 1e-5)
        assertEquals(241.058 / 100.0, hundred.endInclusive, 1e-5)
    }

    @Test
    fun averageNeesBounds_hundredDegreesOfFreedom_matchTabulatedChiSquareValues() {
        // 50 samples of dimension 2: 100 degrees of freedom, 74.2219 and 129.561, over 50. The
        // lower bound comes from the Wilson-Hilferty approximation (the upstream quantile fails
        // there), whose error at 100 degrees of freedom is below 0.01 on the quantile
        val fifty = Metrics.averageNeesBounds(2, 50)
        assertEquals(74.2219 / 50.0, fifty.start, 0.01 / 50.0)
        assertEquals(129.561 / 50.0, fifty.endInclusive, 0.01 / 50.0)
    }

    @Test
    fun averageNeesBounds_degreesOfFreedomOfTheUpstreamDefect_doNotThrow() {
        for (degreesOfFreedom in 90..210) {
            val bounds = Metrics.averageNeesBounds(1, degreesOfFreedom)
            assertTrue("$degreesOfFreedom: $bounds", bounds.start < 1.0 && 1.0 < bounds.endInclusive)
            assertTrue("$degreesOfFreedom: $bounds", bounds.start > 0.7 && bounds.endInclusive < 1.35)
        }
    }

    @Ignore(
        "Known upstream bug (irurueta-statistics 1.4.1): ChiSqDist.invcdf throws " +
            "MaxIterationsExceededException for the lower quantiles of about 98 to 199 degrees " +
            "of freedom, because the series of the incomplete gamma function (Gamma.gser) " +
            "compares its running argument a + i, not the iteration count, with the limit of 100"
    )
    @Test
    fun chiSquareQuantile_hundredDegreesOfFreedom_matchesTabulatedValue() {
        assertEquals(74.2219, ChiSqDist.invcdf(0.025, 100.0), 1e-3)
    }

    @Test
    fun averageNeesBounds_manySamples_narrowAroundTheDimension() {
        // Wilson-Hilferty approximation of the chi-square quantile, accurate to better than
        // 1e-4 relative for thousands of degrees of freedom:
        // chi2_nu(p) = nu * (1 - 2 / (9 nu) + z_p * sqrt(2 / (9 nu)))^3
        val nu = (DIMENSION_3D * DRAWS).toDouble()
        val a = 2.0 / (9.0 * nu)
        val expectedLower = nu * (1.0 - a - Z_95 * sqrt(a)).pow(3) / DRAWS
        val expectedUpper = nu * (1.0 - a + Z_95 * sqrt(a)).pow(3) / DRAWS

        val bounds = Metrics.averageNeesBounds(DIMENSION_3D, DRAWS)

        assertEquals(expectedLower, bounds.start, 1e-3)
        assertEquals(expectedUpper, bounds.endInclusive, 1e-3)
        assertTrue(bounds.start < DIMENSION_3D && DIMENSION_3D < bounds.endInclusive)
        // a wider confidence gives a wider interval, and more samples a narrower one
        val wider = Metrics.averageNeesBounds(DIMENSION_3D, DRAWS, 0.99)
        assertTrue(wider.start < bounds.start && wider.endInclusive > bounds.endInclusive)
        val fewer = Metrics.averageNeesBounds(DIMENSION_3D, DRAWS / 10)
        assertTrue(fewer.start < bounds.start && fewer.endInclusive > bounds.endInclusive)
    }

    @Test
    fun averageNeesBounds_invalidArguments_throw() {
        assertThrows(IllegalArgumentException::class.java) { Metrics.averageNeesBounds(0, 10) }
        assertThrows(IllegalArgumentException::class.java) { Metrics.averageNeesBounds(2, 0) }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.averageNeesBounds(2, 10, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.averageNeesBounds(2, 10, 1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            Metrics.averageNeesBounds(2, 10, Double.NaN)
        }
    }

    @Test
    fun meanNees_ofSeededDrawsFromKnownCovariance_isInsideTheBounds() {
        // e = L·z with z standard normal has covariance P = L·Lᵀ
        val random = Random(SEED)
        val z = DoubleArray(DIMENSION_3D)
        var sum = 0.0
        var sumOverConfident = 0.0
        val halved = DoubleArray(COVARIANCE_3D.size) { COVARIANCE_3D[it] / 2.0 }
        repeat(DRAWS) {
            for (i in z.indices) {
                z[i] = random.nextGaussian()
            }
            val error = multiply(CHOLESKY_3D, z)
            sum += Metrics.nees(error, COVARIANCE_3D)
            sumOverConfident += Metrics.nees(error, halved)
        }

        val bounds = Metrics.averageNeesBounds(DIMENSION_3D, DRAWS)

        assertTrue(sum / DRAWS in bounds)
        // a covariance reported at half its real value doubles the NEES: detected as
        // over-confident
        assertTrue(sumOverConfident / DRAWS > bounds.endInclusive)
    }

    private fun rotZ(angle: Double) = Quaternion(cos(angle / 2), 0.0, 0.0, sin(angle / 2))

    /**
     * Multiplies a 3x3 row-major matrix by a vector.
     */
    private fun multiply(matrixRowMajor: DoubleArray, vector: DoubleArray): DoubleArray =
        DoubleArray(DIMENSION_3D) { row ->
            var sum = 0.0
            for (column in 0 until DIMENSION_3D) {
                sum += matrixRowMajor[DIMENSION_3D * row + column] * vector[column]
            }
            sum
        }

    private companion object {
        const val SEED = 56L

        const val DRAWS = 2000

        const val DIMENSION_3D = 3

        /**
         * Standard normal quantile of 97.5%, the factor of a two-sided 95% interval.
         */
        const val Z_95 = 1.959963984540054

        /**
         * Lower triangular factor `L` (row-major) of [COVARIANCE_3D].
         */
        val CHOLESKY_3D = doubleArrayOf(
            2.0, 0.0, 0.0,
            1.0, 1.5, 0.0,
            -0.5, 0.25, 0.5
        )

        /**
         * Covariance `P = L·Lᵀ` (row-major) of the errors drawn with [CHOLESKY_3D].
         */
        val COVARIANCE_3D = doubleArrayOf(
            4.0, 2.0, -1.0,
            2.0, 3.25, -0.125,
            -1.0, -0.125, 0.5625
        )
    }
}
