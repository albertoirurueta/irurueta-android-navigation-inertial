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

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.roundToInt
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Tests of [SyntheticFixSettings] and [PositionFixSimulator].
 *
 * The fixes solved from ranges are compared with the analytic truth (noise-free ranges), with the
 * covariance they report (NEES, with and without an access point offset) and with a covariance
 * computed by hand. The synthetic fixes are compared with their configured statistics.
 */
class PositionFixSimulatorTest {

    @Test
    fun syntheticFixSettings_defaults_areTheDocumentedOnes() {
        val settings = SyntheticFixSettings()

        assertEquals(3.0, settings.periodSeconds, 0.0)
        assertEquals(4.0, settings.horizontalStdMeters, 0.0)
        assertEquals(2.0, settings.verticalStdMeters, 0.0)
        assertEquals(0.0, settings.correlationSeconds, 0.0)
        assertEquals(0.5, settings.latencySeconds, 0.0)
    }

    @Test
    fun syntheticFixSettings_invalidArguments_throw() {
        val invalid = listOf<() -> SyntheticFixSettings>(
            { SyntheticFixSettings(periodSeconds = 0.0) },
            { SyntheticFixSettings(periodSeconds = -1.0) },
            { SyntheticFixSettings(periodSeconds = Double.NaN) },
            { SyntheticFixSettings(periodSeconds = Double.POSITIVE_INFINITY) },
            { SyntheticFixSettings(horizontalStdMeters = -0.1) },
            { SyntheticFixSettings(horizontalStdMeters = Double.NaN) },
            { SyntheticFixSettings(verticalStdMeters = -0.1) },
            { SyntheticFixSettings(verticalStdMeters = Double.POSITIVE_INFINITY) },
            { SyntheticFixSettings(correlationSeconds = -1.0) },
            { SyntheticFixSettings(correlationSeconds = Double.NaN) },
            { SyntheticFixSettings(latencySeconds = -0.1) },
            { SyntheticFixSettings(latencySeconds = Double.NaN) }
        )

        for (create in invalid) {
            assertThrows(IllegalArgumentException::class.java) { create() }
        }
    }

    @Test
    fun fromRanges_noiseFreeRanges2D_giveTruePosition() {
        // a horizontal move at the assumed height of the device
        val trajectory = Trajectories.moveAndStop(
            6.0, 8.0, 1.0, 12.0, doubleArrayOf(1.0, 0.5, 0.0)
        )
        val plan = room()
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(0.5))

        val fixes = PositionFixSimulator.fromRanges(trajectory, ranges, plan, 0.5)

        assertEquals(25, fixes.size)
        for (fix in fixes) {
            assertEquals(4, fix.accessPointIds.size)
            assertEquals(DEVICE_HEIGHT, fix.truePositionMap[2], 1e-12)
            assertEquals(DEVICE_HEIGHT, fix.positionMap[2], 0.0)
            assertTrue(distance(fix.positionMap, fix.truePositionMap) < MILLIMETER)
        }
        // the device really moved, so the fixes follow it
        assertTrue(distance(fixes.first().positionMap, fixes.last().positionMap) > 5.0)
    }

    @Test
    fun fromRanges_noiseFreeRanges3D_giveTruePosition() {
        // the move also climbs, so the height differs from the initial one of the solve
        val trajectory = Trajectories.moveAndStop(
            6.0, 8.0, 1.0, 12.0, doubleArrayOf(1.0, 0.5, 0.1)
        )
        val plan = room3D()
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(0.5))

        val fixes =
            PositionFixSimulator.fromRanges(trajectory, ranges, plan, 0.5, solve3D = true)

        assertEquals(25, fixes.size)
        for (fix in fixes) {
            assertEquals(5, fix.accessPointIds.size)
            assertTrue(distance(fix.positionMap, fix.truePositionMap) < MILLIMETER)
        }
        assertTrue(fixes.last().truePositionMap[2] - fixes.first().truePositionMap[2] > 0.4)
    }

    @Test
    fun fromRanges_whiteNoiseOnly_horizontalNeesIsInsideBounds() {
        val trajectory = Trajectories.staticFlat(NEES_DURATION)
        val plan = room()
        val ranges =
            RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0, NOISE_STD), SEED)

        val fixes = PositionFixSimulator.fromRanges(trajectory, ranges, plan, 1.0)

        assertEquals(NEES_FIXES, fixes.size)
        val bounds = Metrics.averageNeesBounds(2, fixes.size)
        val meanNees = meanHorizontalNees(fixes)
        assertTrue("mean NEES $meanNees not in $bounds", meanNees in bounds)
        // the error is not biased: its mean is within 5 standard deviations of the mean
        val tolerance = SIGMAS * NOISE_STD / sqrt(fixes.size.toDouble())
        assertTrue(abs(meanError(fixes, 0)) < tolerance)
        assertTrue(abs(meanError(fixes, 1)) < tolerance)
    }

    @Test
    fun fromRanges_accessPointOffset_biasesTheFixAndNeesLeavesBounds() {
        // documented limit: the covariance ignores the offsets, so it is optimistic
        val trajectory = Trajectories.staticFlat(NEES_DURATION)
        val plan = room()
        val errors = noErrors(1.0, NOISE_STD, mapOf("ap-0" to OFFSET))
        val ranges = RttRangeSimulator.simulate(trajectory, plan, errors, SEED)

        val fixes = PositionFixSimulator.fromRanges(trajectory, ranges, plan, 1.0)

        assertEquals(NEES_FIXES, fixes.size)
        val bias = sqrt(
            meanError(fixes, 0) * meanError(fixes, 0) + meanError(fixes, 1) * meanError(fixes, 1)
        )
        assertTrue("bias $bias", bias > 0.5)
        val bounds = Metrics.averageNeesBounds(2, fixes.size)
        val meanNees = meanHorizontalNees(fixes)
        assertTrue("mean NEES $meanNees in $bounds", meanNees > bounds.endInclusive)
        // the reported covariance is the same as without the offset (to first order)
        val unbiased = PositionFixSimulator.fromRanges(
            trajectory,
            RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0, NOISE_STD), SEED),
            plan,
            1.0
        )
        assertEquals(unbiased[0].covariance[0], fixes[0].covariance[0], 0.1)
        assertEquals(unbiased[0].covariance[4], fixes[0].covariance[4], 0.1)
    }

    @Test
    fun fromRanges_fewerThanThreeAccessPoints2D_giveNoFix() {
        val trajectory = Trajectories.staticFlat(5.0)
        val all = room()
        val two = FloorPlan(all.frame, all.accessPoints.take(2))
        val three = FloorPlan(all.frame, all.accessPoints.take(3))

        val fromTwo = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, two, noErrors(1.0)), two, 1.0
        )
        val fromThree = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, three, noErrors(1.0)), three, 1.0
        )
        // ranges to four access points, but only two of them are in the plan given to the solve
        val unknown = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, all, noErrors(1.0)), two, 1.0
        )

        assertTrue(fromTwo.isEmpty())
        assertEquals(6, fromThree.size)
        assertTrue(unknown.isEmpty())
        assertTrue(
            PositionFixSimulator.fromRanges(trajectory, emptyList(), all, 1.0).isEmpty()
        )
    }

    @Test
    fun fromRanges_fewerThanFourAccessPoints3D_giveNoFix() {
        val trajectory = Trajectories.staticFlat(5.0)
        val all = room3D()
        val three = FloorPlan(all.frame, all.accessPoints.take(3))
        val four = FloorPlan(all.frame, all.accessPoints.take(4))

        val fromThree = PositionFixSimulator.fromRanges(
            trajectory,
            RttRangeSimulator.simulate(trajectory, three, noErrors(1.0)),
            three,
            1.0,
            solve3D = true
        )
        val fromFour = PositionFixSimulator.fromRanges(
            trajectory,
            RttRangeSimulator.simulate(trajectory, four, noErrors(1.0)),
            four,
            1.0,
            solve3D = true
        )

        assertTrue(fromThree.isEmpty())
        assertEquals(6, fromFour.size)
        for (fix in fromFour) {
            assertTrue(distance(fix.positionMap, fix.truePositionMap) < MILLIMETER)
        }
    }

    @Test
    fun fromRanges_singularGeometry_givesNoFix() {
        // coplanar access points and a start on their plane: the height column of the Jacobian is
        // exactly zero, so the normal matrix is singular and the solve gives up
        val trajectory = Trajectories.staticFlat(5.0)
        val plan = room()
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0))

        val fixes = PositionFixSimulator.fromRanges(
            trajectory, ranges, plan, 1.0, solve3D = true, deviceHeightMeters = AP_HEIGHT
        )

        assertTrue(fixes.isEmpty())
    }

    @Test
    fun fromRanges_inconsistentRanges_giveNoFix() {
        // three access points at the same place cannot fix a position
        val trajectory = Trajectories.staticFlat(5.0)
        val plan = FloorPlan(
            frame(),
            listOf(
                AccessPoint("a", doubleArrayOf(3.0, 4.0, AP_HEIGHT)),
                AccessPoint("b", doubleArrayOf(3.0, 4.0, AP_HEIGHT)),
                AccessPoint("c", doubleArrayOf(3.0, 4.0, AP_HEIGHT))
            )
        )
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0))

        assertTrue(PositionFixSimulator.fromRanges(trajectory, ranges, plan, 1.0).isEmpty())
    }

    @Test
    fun fromRanges_timestampIsTheMeanOfTheLatestRangeOfEachAccessPoint() {
        val trajectory = Trajectories.moveAndStop(4.0, 4.0, 0.0, 6.0)
        val plan = room()
        val ids = plan.accessPoints.map { it.id }
        val start = SensorStreamSimulator.START_TIMESTAMP_NS
        // window [1 s, 2 s): ap-0 has two ranges; the first one is wrong and must be replaced
        val times = longArrayOf(1_100_000_000L, 1_300_000_000L, 1_600_000_000L, 1_900_000_000L)
        val mean = start + 1_475_000_000L
        val truthAtMean = plan.frame.enuToMap(trajectory.truthAt(1.475).positionEnu)
        val ranges = ArrayList<SimulatedRange>()
        ranges.add(range(ids[0], start + 1_000_000_000L, 0L, 99.0))
        for (i in ids.indices) {
            // ranges that are exact for the position at the mean timestamp
            val d = distance(truthAtMean, plan.accessPoints[i].positionMap)
            ranges.add(range(ids[i], start + times[i], (i + 1) * 10_000_000L, d))
        }
        // window [3 s, 4 s): only two access points, no fix
        ranges.add(range(ids[0], start + 3_000_000_000L, 0L, 5.0))
        ranges.add(range(ids[1], start + 3_500_000_000L, 0L, 5.0))

        val fixes = PositionFixSimulator.fromRanges(
            trajectory, ranges.reversed(), plan, 1.0, latencySeconds = 0.25
        )

        assertEquals(1, fixes.size)
        val fix = fixes[0]
        assertEquals(mean, fix.timestampNs)
        // 250 ms after the last range used is delivered (1.9 s + 40 ms)
        assertEquals(start + 1_940_000_000L + 250_000_000L, fix.deliveryTimestampNs)
        assertEquals(ids, fix.accessPointIds)
        assertEquals(FLOOR, fix.floor)
        assertArrayEquals(truthAtMean, fix.truePositionMap, 0.0)
        assertTrue(distance(fix.positionMap, truthAtMean) < MILLIMETER)
    }

    @Test
    fun fromRanges_covariance2D_isTheInverseOfTheNormalMatrix() {
        val trajectory = Trajectories.staticFlat(1.0)
        val plan = room()
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0))
        val heightStd = 0.3

        val fix = PositionFixSimulator.fromRanges(
            trajectory, ranges, plan, 5.0, heightStdMeters = heightStd
        ).single()

        // Jᵀ W J at the truth, with the weight of a noise-free range, inverted by hand (2x2)
        val minStd = PositionFixSimulator.MIN_RANGE_STD_METERS
        val weight = 1.0 / (minStd * minStd)
        var a = 0.0
        var b = 0.0
        var d = 0.0
        for (accessPoint in plan.accessPoints) {
            val distance = distance(fix.truePositionMap, accessPoint.positionMap)
            val jx = (fix.truePositionMap[0] - accessPoint.positionMap[0]) / distance
            val jy = (fix.truePositionMap[1] - accessPoint.positionMap[1]) / distance
            a += weight * jx * jx
            b += weight * jx * jy
            d += weight * jy * jy
        }
        val det = a * d - b * b
        val expected = doubleArrayOf(
            d / det, -b / det, 0.0,
            -b / det, a / det, 0.0,
            0.0, 0.0, heightStd * heightStd
        )
        for (i in expected.indices) {
            assertEquals(expected[i], fix.covariance[i], 1e-5 * abs(expected[i]))
        }
    }

    @Test
    fun fromRanges_covariance3D_isSymmetricAndReportsTheHeight() {
        val trajectory = Trajectories.staticFlat(1.0)
        val plan = room3D()
        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(1.0, NOISE_STD), SEED)

        val fix =
            PositionFixSimulator.fromRanges(trajectory, ranges, plan, 5.0, solve3D = true).single()

        val p = fix.covariance
        for (i in 0 until 3) {
            assertTrue(p[3 * i + i] > 0.0)
            for (j in 0 until 3) {
                assertEquals(p[3 * i + j], p[3 * j + i], 1e-9)
            }
        }
        // access points close to one plane: the height is the worst observed coordinate
        assertTrue(p[8] > p[0])
        assertTrue(p[8] > p[4])
        // the 3D NEES of a single fix is finite and plausible for 3 degrees of freedom
        val error = DoubleArray(3) { fix.positionMap[it] - fix.truePositionMap[it] }
        assertTrue(Metrics.nees(error, p) < 30.0)
    }

    @Test
    fun fromRanges_sameRanges_sameFixes() {
        val trajectory = Trajectories.moveAndStop(4.0, 4.0, 0.0, 20.0)
        val plan = room()
        val errors = noErrors(0.5, NOISE_STD)

        val first = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, plan, errors, SEED), plan, 2.0
        )
        val second = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, plan, errors, SEED), plan, 2.0
        )
        val other = PositionFixSimulator.fromRanges(
            trajectory, RttRangeSimulator.simulate(trajectory, plan, errors, SEED + 1), plan, 2.0
        )

        // ranges every 0.5 s for 20 s: windows of 2 s give 11 fixes (the last holds one request)
        assertEquals(11, first.size)
        assertEqualFixes(first, second)
        assertFalse(first[0].positionMap.contentEquals(other[0].positionMap))
    }

    @Test
    fun fromRanges_invalidArguments_throw() {
        val trajectory = Trajectories.staticFlat(1.0)
        val plan = room()
        val invalid = listOf<() -> Unit>(
            { PositionFixSimulator.fromRanges(trajectory, emptyList(), plan, 0.0) },
            { PositionFixSimulator.fromRanges(trajectory, emptyList(), plan, -1.0) },
            { PositionFixSimulator.fromRanges(trajectory, emptyList(), plan, Double.NaN) },
            { PositionFixSimulator.fromRanges(trajectory, emptyList(), plan, 1e-12) },
            {
                PositionFixSimulator.fromRanges(
                    trajectory, emptyList(), plan, 1.0, latencySeconds = -0.1
                )
            },
            {
                PositionFixSimulator.fromRanges(
                    trajectory, emptyList(), plan, 1.0, latencySeconds = Double.NaN
                )
            },
            {
                PositionFixSimulator.fromRanges(
                    trajectory, emptyList(), plan, 1.0, deviceHeightMeters = Double.NaN
                )
            },
            {
                PositionFixSimulator.fromRanges(
                    trajectory, emptyList(), plan, 1.0, heightStdMeters = 0.0
                )
            },
            {
                PositionFixSimulator.fromRanges(
                    trajectory, emptyList(), plan, 1.0, heightStdMeters = Double.NaN
                )
            }
        )

        for (call in invalid) {
            assertThrows(IllegalArgumentException::class.java) { call() }
        }
    }

    @Test
    fun synthetic_periodLatencyTruthAndCovariance_areTheConfiguredOnes() {
        val trajectory = Trajectories.moveAndStop(4.0, 4.0, 0.0, 10.0)
        val plan = room()
        val settings = SyntheticFixSettings(
            periodSeconds = 2.5,
            horizontalStdMeters = 3.0,
            verticalStdMeters = 1.5,
            latencySeconds = 0.75
        )

        val fixes = PositionFixSimulator.synthetic(trajectory, plan, settings, SEED)

        // t = 0, 2.5, 5, 7.5 and 10 s
        assertEquals(5, fixes.size)
        val expectedCovariance = doubleArrayOf(9.0, 0.0, 0.0, 0.0, 9.0, 0.0, 0.0, 0.0, 2.25)
        for ((k, fix) in fixes.withIndex()) {
            val t = 2.5 * k
            val timestampNs = SensorStreamSimulator.START_TIMESTAMP_NS + (t * 1e9).roundToLong()
            assertEquals(timestampNs, fix.timestampNs)
            assertEquals(timestampNs + 750_000_000L, fix.deliveryTimestampNs)
            assertArrayEquals(
                plan.frame.enuToMap(trajectory.truthAt(t).positionEnu), fix.truePositionMap, 0.0
            )
            assertArrayEquals(expectedCovariance, fix.covariance, 0.0)
            assertEquals(FLOOR, fix.floor)
            assertTrue(fix.accessPointIds.isEmpty())
        }
        // the covariance of each fix is its own array
        fixes[0].covariance[0] = -1.0
        assertEquals(9.0, fixes[1].covariance[0], 0.0)
    }

    @Test
    fun synthetic_defaultSettings_areUsed() {
        val trajectory = Trajectories.staticFlat(9.0)

        val fixes = PositionFixSimulator.synthetic(trajectory, room())

        assertEquals(4, fixes.size)
        assertEquals(3_000_000_000L, fixes[1].timestampNs - fixes[0].timestampNs)
        assertEquals(500_000_000L, fixes[0].deliveryTimestampNs - fixes[0].timestampNs)
        assertEquals(16.0, fixes[0].covariance[0], 0.0)
        assertEquals(4.0, fixes[0].covariance[8], 0.0)
    }

    @Test
    fun synthetic_whiteError_hasTheConfiguredStandardDeviations() {
        val settings = SyntheticFixSettings()
        val trajectory = Trajectories.staticFlat((WHITE_FIXES - 1) * settings.periodSeconds)

        val fixes = PositionFixSimulator.synthetic(trajectory, room(), settings, SEED)

        assertEquals(WHITE_FIXES, fixes.size)
        val n = fixes.size.toDouble()
        val std = doubleArrayOf(
            settings.horizontalStdMeters, settings.horizontalStdMeters, settings.verticalStdMeters
        )
        for (axis in 0 until 3) {
            val errors = errorsOf(fixes, axis)
            // standard deviation of the mean σ / sqrt(n) and of the deviation σ / sqrt(2 n)
            assertEquals(0.0, errors.average(), SIGMAS * std[axis] / sqrt(n))
            assertEquals(std[axis], rms(errors), SIGMAS * std[axis] / sqrt(2.0 * n))
            // white: consecutive fixes are not correlated (deviation 1 / sqrt(n))
            assertEquals(0.0, autocorrelation(errors, 1), SIGMAS / sqrt(n))
        }
        // the axes are independent
        assertEquals(
            0.0, correlation(errorsOf(fixes, 0), errorsOf(fixes, 1)), SIGMAS / sqrt(n)
        )
        assertEquals(
            0.0, correlation(errorsOf(fixes, 0), errorsOf(fixes, 2)), SIGMAS / sqrt(n)
        )
    }

    @Test
    fun synthetic_correlatedError_hasTheAutocorrelationOfAGaussMarkovProcess() {
        val settings = SyntheticFixSettings(
            periodSeconds = 1.0,
            horizontalStdMeters = 3.0,
            verticalStdMeters = 1.0,
            correlationSeconds = CORRELATION_SECONDS
        )
        val trajectory = Trajectories.staticFlat(CORRELATED_FIXES - 1.0)

        val fixes = PositionFixSimulator.synthetic(trajectory, room(), settings, SEED)

        assertEquals(CORRELATED_FIXES, fixes.size)
        val lag = (CORRELATION_SECONDS / settings.periodSeconds).roundToInt()
        // a correlated series has about n (1 − φ²) / (1 + φ²) independent samples
        val phi2 = exp(-2.0 * settings.periodSeconds / CORRELATION_SECONDS)
        val effective = fixes.size * (1.0 - phi2) / (1.0 + phi2)
        val std = doubleArrayOf(3.0, 3.0, 1.0)
        for (axis in 0 until 3) {
            val errors = errorsOf(fixes, axis)
            assertEquals(std[axis], rms(errors), SIGMAS * std[axis] / sqrt(2.0 * effective))
            // e⁻¹ at one correlation time
            assertEquals(exp(-1.0), autocorrelation(errors, lag), SIGMAS / sqrt(effective))
            assertEquals(exp(-2.0), autocorrelation(errors, 2 * lag), SIGMAS / sqrt(effective))
        }
    }

    @Test
    fun synthetic_sameSeed_sameFixes() {
        val trajectory = Trajectories.staticFlat(60.0)
        val plan = room()
        val settings = SyntheticFixSettings(correlationSeconds = 10.0)

        val first = PositionFixSimulator.synthetic(trajectory, plan, settings, SEED)
        val second = PositionFixSimulator.synthetic(trajectory, plan, settings, SEED)
        val other = PositionFixSimulator.synthetic(trajectory, plan, settings, SEED + 1)

        assertEquals(21, first.size)
        assertEqualFixes(first, second)
        assertFalse(first[0].positionMap.contentEquals(other[0].positionMap))
    }

    /**
     * Map frame in which the origin of the trajectories (ENU zero) is at `(8, 6)` and at the
     * default height of the device above the floor.
     */
    private fun frame() = MapFrame(
        doubleArrayOf(-8.0, -6.0, -DEVICE_HEIGHT - FLOOR_HEIGHT),
        floorHeightMeters = FLOOR_HEIGHT,
        floor = FLOOR
    )

    /** Room of 20 m by 15 m with one access point per corner, all at the same height. */
    private fun room() = FloorPlan(
        frame(),
        listOf(
            AccessPoint("ap-0", doubleArrayOf(0.0, 0.0, AP_HEIGHT)),
            AccessPoint("ap-1", doubleArrayOf(20.0, 0.0, AP_HEIGHT)),
            AccessPoint("ap-2", doubleArrayOf(20.0, 15.0, AP_HEIGHT)),
            AccessPoint("ap-3", doubleArrayOf(0.0, 15.0, AP_HEIGHT))
        )
    )

    /** The same room with access points at different heights, so that the height is observable. */
    private fun room3D() = FloorPlan(
        frame(),
        listOf(
            AccessPoint("ap-0", doubleArrayOf(0.0, 0.0, 2.8)),
            AccessPoint("ap-1", doubleArrayOf(20.0, 0.0, 0.4)),
            AccessPoint("ap-2", doubleArrayOf(20.0, 15.0, 3.0)),
            AccessPoint("ap-3", doubleArrayOf(0.0, 15.0, 0.6)),
            AccessPoint("ap-4", doubleArrayOf(10.0, 7.0, 3.2))
        )
    )

    /**
     * Error model with white noise and fixed offsets only: no drawn offset, obstruction, outlier,
     * dropout nor latency.
     */
    private fun noErrors(
        rangingPeriodSeconds: Double,
        noiseStdMeters: Double = 0.0,
        offsets: Map<String, Double> = emptyMap()
    ) = RttErrorModel(
        noiseStdMeters = noiseStdMeters,
        offsetMinMeters = 0.0,
        offsetMaxMeters = 0.0,
        offsets = offsets,
        rangingPeriodSeconds = rangingPeriodSeconds,
        latencySeconds = 0.0
    )

    /** Hand-made range with a reported standard deviation of 0.5 m. */
    private fun range(id: String, timestampNs: Long, latencyNs: Long, distance: Double) =
        SimulatedRange(
            id, timestampNs, timestampNs + latencyNs, distance, 0.5, distance, false, false
        )

    /** Errors (estimated minus true) of one axis of the fixes, in time order. */
    private fun errorsOf(fixes: List<SimulatedPositionFix>, axis: Int): DoubleArray =
        DoubleArray(fixes.size) { fixes[it].positionMap[axis] - fixes[it].truePositionMap[axis] }

    /** Mean error of one axis of the fixes. */
    private fun meanError(fixes: List<SimulatedPositionFix>, axis: Int): Double =
        errorsOf(fixes, axis).average()

    /** Mean NEES of the horizontal error against the horizontal 2x2 block of the covariance. */
    private fun meanHorizontalNees(fixes: List<SimulatedPositionFix>): Double =
        fixes.map { fix ->
            val error = doubleArrayOf(
                fix.positionMap[0] - fix.truePositionMap[0],
                fix.positionMap[1] - fix.truePositionMap[1]
            )
            val p = fix.covariance
            Metrics.nees(error, doubleArrayOf(p[0], p[1], p[3], p[4]))
        }.average()

    /** Asserts that two lists of fixes have the same values in every field. */
    private fun assertEqualFixes(
        expected: List<SimulatedPositionFix>,
        actual: List<SimulatedPositionFix>
    ) {
        assertEquals(expected.size, actual.size)
        for (i in expected.indices) {
            assertEquals(expected[i].timestampNs, actual[i].timestampNs)
            assertEquals(expected[i].deliveryTimestampNs, actual[i].deliveryTimestampNs)
            assertArrayEquals(expected[i].positionMap, actual[i].positionMap, 0.0)
            assertArrayEquals(expected[i].covariance, actual[i].covariance, 0.0)
            assertEquals(expected[i].floor, actual[i].floor)
            assertArrayEquals(expected[i].truePositionMap, actual[i].truePositionMap, 0.0)
            assertEquals(expected[i].accessPointIds, actual[i].accessPointIds)
        }
    }

    /** Root mean square of a series (its standard deviation about a zero mean). */
    private fun rms(values: DoubleArray): Double = sqrt(values.sumOf { it * it } / values.size)

    /** Autocorrelation of a zero-mean series at a lag, normalised by its mean square. */
    private fun autocorrelation(values: DoubleArray, lag: Int): Double {
        var sum = 0.0
        for (i in 0 until values.size - lag) {
            sum += values[i] * values[i + lag]
        }
        return sum / (values.size - lag) / (rms(values) * rms(values))
    }

    /** Correlation coefficient of two zero-mean series of the same size. */
    private fun correlation(a: DoubleArray, b: DoubleArray): Double {
        var sum = 0.0
        for (i in a.indices) {
            sum += a[i] * b[i]
        }
        return sum / a.size / (rms(a) * rms(b))
    }

    /** Euclidean distance between two positions of the same frame. */
    private fun distance(a: DoubleArray, b: DoubleArray): Double {
        val dx = a[0] - b[0]
        val dy = a[1] - b[1]
        val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private companion object {
        /** Seed of the simulations. */
        const val SEED = 7L

        /** Width of the statistical tolerances, in standard deviations of the estimate. */
        const val SIGMAS = 5.0

        /** One millimeter, in meters. */
        const val MILLIMETER = 1e-3

        /** Height of the device above the floor, in meters (the default of the simulator). */
        const val DEVICE_HEIGHT = PositionFixSimulator.DEFAULT_DEVICE_HEIGHT_METERS

        /** Height of the floor above the up component of the map origin, in meters. */
        const val FLOOR_HEIGHT = 3.0

        /** Index of the floor of the plan. */
        const val FLOOR = 2

        /** Height of the access points of the flat room above the floor, in meters. */
        const val AP_HEIGHT = 2.5

        /** White noise of the ranges, in meters. */
        const val NOISE_STD = 0.75

        /** Offset of one access point in the biased test, in meters. */
        const val OFFSET = 3.0

        /** Duration of the consistency runs, in seconds (one fix per second). */
        const val NEES_DURATION = 400.0

        /**
         * Fixes of the consistency runs. Twice this number (802 degrees of freedom) is outside the
         * band of 98 to 199 where `ChiSqDist.invcdf` of irurueta-statistics 1.4.1 fails.
         */
        const val NEES_FIXES = 401

        /** Fixes of the white synthetic run. */
        const val WHITE_FIXES = 20_001

        /** Fixes of the correlated synthetic run. */
        const val CORRELATED_FIXES = 50_001

        /** Correlation time of the correlated synthetic run, in seconds. */
        const val CORRELATION_SECONDS = 5.0
    }
}
