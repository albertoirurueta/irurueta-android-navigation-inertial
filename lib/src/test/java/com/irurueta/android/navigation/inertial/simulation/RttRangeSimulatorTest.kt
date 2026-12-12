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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.roundToInt
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Tests of [RttErrorModel], [SimulatedPositionFix] and [RttRangeSimulator].
 *
 * The statistical tests compare the simulated errors with their analytic mean, standard deviation
 * and autocorrelation, within tolerances expressed in standard deviations of the estimate.
 */
class RttRangeSimulatorTest {

    @Test
    fun errorModel_defaults_areTheDocumentedOnes() {
        val errors = RttErrorModel()

        assertEquals(0.75, errors.noiseStdMeters, 0.0)
        assertEquals(0.5, errors.offsetMinMeters, 0.0)
        assertEquals(2.0, errors.offsetMaxMeters, 0.0)
        assertTrue(errors.offsets.isEmpty())
        assertEquals(30.0, errors.meanLineOfSightSeconds, 0.0)
        assertEquals(0.0, errors.meanNonLineOfSightSeconds, 0.0)
        assertEquals(2.0, errors.nlosBiasMeanMeters, 0.0)
        assertEquals(1.0, errors.nlosBiasStdMeters, 0.0)
        assertEquals(5.0, errors.nlosCorrelationSeconds, 0.0)
        assertEquals(0.0, errors.outlierProbability, 0.0)
        assertEquals(5.0, errors.outlierMinMeters, 0.0)
        assertEquals(20.0, errors.outlierMaxMeters, 0.0)
        assertEquals(0.0, errors.dropoutProbability, 0.0)
        assertEquals(40.0, errors.maxRangeMeters, 0.0)
        assertEquals(1.0, errors.rangingPeriodSeconds, 0.0)
        assertEquals(0.1, errors.latencySeconds, 0.0)
        assertEquals(0.0, errors.latencyJitterSeconds, 0.0)
        assertEquals(1.0, errors.reportedStdFactor, 0.0)
        assertEquals(0.75, errors.reportedStdMeters, 0.0)
        assertEquals(1.5, RttErrorModel(reportedStdFactor = 2.0).reportedStdMeters, 0.0)
    }

    @Test
    fun errorModel_invalidArguments_throw() {
        val invalid = listOf<() -> RttErrorModel>(
            { RttErrorModel(noiseStdMeters = -0.1) },
            { RttErrorModel(noiseStdMeters = Double.NaN) },
            { RttErrorModel(offsetMinMeters = 2.5) },
            { RttErrorModel(offsetMaxMeters = Double.POSITIVE_INFINITY) },
            { RttErrorModel(offsets = mapOf("ap-1" to Double.NaN)) },
            { RttErrorModel(meanLineOfSightSeconds = 0.0) },
            { RttErrorModel(meanNonLineOfSightSeconds = -1.0) },
            { RttErrorModel(nlosBiasMeanMeters = Double.NaN) },
            { RttErrorModel(nlosBiasStdMeters = -1.0) },
            { RttErrorModel(nlosCorrelationSeconds = -1.0) },
            { RttErrorModel(outlierProbability = -0.01) },
            { RttErrorModel(outlierProbability = 1.01) },
            { RttErrorModel(outlierMinMeters = -1.0) },
            { RttErrorModel(outlierMinMeters = 21.0) },
            { RttErrorModel(dropoutProbability = -0.01) },
            { RttErrorModel(dropoutProbability = Double.NaN) },
            { RttErrorModel(maxRangeMeters = 0.0) },
            { RttErrorModel(rangingPeriodSeconds = 0.19) },
            { RttErrorModel(rangingPeriodSeconds = 5.01) },
            { RttErrorModel(rangingPeriodSeconds = Double.NaN) },
            { RttErrorModel(latencySeconds = -0.1) },
            { RttErrorModel(latencyJitterSeconds = 0.11) },
            { RttErrorModel(latencyJitterSeconds = -0.01) },
            { RttErrorModel(reportedStdFactor = 0.0) }
        )
        for (create in invalid) {
            assertThrows(IllegalArgumentException::class.java) { create() }
        }

        // the limits of the ranging period are valid
        assertEquals(0.2, RttErrorModel(rangingPeriodSeconds = 0.2).rangingPeriodSeconds, 0.0)
        assertEquals(5.0, RttErrorModel(rangingPeriodSeconds = 5.0).rangingPeriodSeconds, 0.0)
    }

    @Test
    fun positionFix_invalidSizes_throw() {
        val p = DoubleArray(3)
        val fix = SimulatedPositionFix(1L, 2L, p, DoubleArray(9), 1, p, listOf("ap-1"))
        assertEquals(1L, fix.timestampNs)
        assertEquals(2L, fix.deliveryTimestampNs)
        assertEquals(1, fix.floor)
        assertEquals(listOf("ap-1"), fix.accessPointIds)

        assertThrows(IllegalArgumentException::class.java) {
            SimulatedPositionFix(1L, 2L, DoubleArray(2), DoubleArray(9), 0, p, emptyList())
        }
        assertThrows(IllegalArgumentException::class.java) {
            SimulatedPositionFix(1L, 2L, p, DoubleArray(6), 0, p, emptyList())
        }
        assertThrows(IllegalArgumentException::class.java) {
            SimulatedPositionFix(1L, 2L, p, DoubleArray(9), 0, DoubleArray(4), emptyList())
        }
    }

    @Test
    fun simulate_noErrors_distanceIsTheTrueDistanceInEnu() {
        // A rotated, left-handed plan on an upper floor: the distance must be the one in ENU.
        val frame = MapFrame(
            doubleArrayOf(-4.0, 7.5, 1.0),
            xAxisYawRad = -2.1,
            yDown = true,
            floorHeightMeters = 3.2,
            floor = 1
        )
        val plan = FloorPlan(
            frame,
            listOf(
                AccessPoint("a", doubleArrayOf(3.0, -2.0, 2.5)),
                AccessPoint("b", doubleArrayOf(-6.0, 4.0, 2.8))
            )
        )
        val trajectory = WalkingTrajectory(
            listOf(
                WalkSegment.Straight(8.0), WalkSegment.Turn(PI / 2.0, 2.0),
                WalkSegment.Stop(2.0), WalkSegment.Straight(5.0)
            ),
            WalkingParameters(startPositionEnu = doubleArrayOf(-3.0, 6.0, 4.2))
        )

        val ranges = RttRangeSimulator.simulate(trajectory, plan, noErrors(0.5))

        val epochs = (trajectory.durationSeconds / 0.5).toInt() + 1
        assertEquals(2 * epochs, ranges.size)
        for ((i, range) in ranges.withIndex()) {
            val accessPoint = plan.accessPoints[i % 2]
            val t = (i / 2) * 0.5
            val expected = distance(
                trajectory.truthAt(t).positionEnu, frame.mapToEnu(accessPoint.positionMap)
            )
            assertEquals(accessPoint.id, range.accessPointId)
            assertEquals(expected, range.trueDistanceMeters, 1e-9)
            assertEquals(range.trueDistanceMeters, range.distanceMeters, 0.0)
            assertFalse(range.nonLineOfSight)
            assertFalse(range.outlier)
        }
    }

    @Test
    fun simulate_floorAboveOrigin_floorHeightIsCountedOnce() {
        // The device is at the ENU origin, 3 m below the floor of the plan, and the access point
        // 2 m above that floor on the same vertical: they are 5 m apart (not 2 m nor 8 m).
        val plan = FloorPlan(
            MapFrame(doubleArrayOf(0.0, 0.0, 0.0), floorHeightMeters = 3.0, floor = 1),
            listOf(AccessPoint("up", doubleArrayOf(0.0, 0.0, 2.0)))
        )

        val ranges = RttRangeSimulator.simulate(Trajectories.staticFlat(2.0), plan, noErrors(1.0))

        assertEquals(3, ranges.size)
        for (range in ranges) {
            assertEquals(5.0, range.trueDistanceMeters, 1e-12)
            assertEquals(5.0, range.distanceMeters, 1e-12)
        }
    }

    @Test
    fun simulate_whiteNoiseOnly_errorHasZeroMeanAndTheConfiguredStd() {
        val trajectory = Trajectories.staticFlat(LONG_SECONDS)
        val errors = noErrors(0.2, noiseStdMeters = NOISE_STD)

        val ranges = RttRangeSimulator.simulate(trajectory, FloorPlans.office(), errors)

        val n = ranges.size
        assertEquals(5 * (LONG_EPOCHS), n)
        val e = DoubleArray(n) { ranges[it].distanceMeters - ranges[it].trueDistanceMeters }
        // the mean of n samples has a standard deviation σ / √n and their standard deviation
        // σ / √(2 n)
        assertEquals(0.0, e.average(), SIGMAS * NOISE_STD / sqrt(n.toDouble()))
        assertEquals(NOISE_STD, std(e), SIGMAS * NOISE_STD / sqrt(2.0 * n))
        assertTrue(ranges.all { it.reportedStdMeters == NOISE_STD })
        assertTrue(ranges.none { it.nonLineOfSight || it.outlier })

        // a wrong reported standard deviation changes the report, not the ranges
        val wrong = RttRangeSimulator.simulate(
            trajectory, FloorPlans.office(),
            noErrors(0.2, noiseStdMeters = NOISE_STD, reportedStdFactor = 0.5)
        )
        assertEquals(n, wrong.size)
        for (i in 0 until n) {
            assertEquals(0.5 * NOISE_STD, wrong[i].reportedStdMeters, 0.0)
            assertEquals(ranges[i].distanceMeters, wrong[i].distanceMeters, 0.0)
        }
    }

    @Test
    fun simulate_drawnOffsets_meanErrorPerAccessPointEqualsItsOffset() {
        val trajectory = Trajectories.staticFlat(LONG_SECONDS)
        val plan = FloorPlans.office()

        // without noise the error of an access point is its offset, constant and within limits
        val exact = RttRangeSimulator.simulate(
            trajectory, plan, RttErrorModel(noiseStdMeters = 0.0, rangingPeriodSeconds = 0.2)
        )
        val offsets = HashMap<String, Double>()
        for (range in exact) {
            val error = range.distanceMeters - range.trueDistanceMeters
            val offset = offsets.getOrPut(range.accessPointId) { error }
            assertEquals(offset, error, 1e-9)
            assertTrue(error > 0.5 - 1e-9 && error < 2.0 + 1e-9)
        }
        assertEquals(5, offsets.size)
        // drawn independently: all different
        assertEquals(5, offsets.values.map { (it * 1e6).roundToLong() }.toSet().size)

        // with noise (same seed, so same offsets) the mean error is the offset
        val noisy = RttRangeSimulator.simulate(
            trajectory, plan, RttErrorModel(noiseStdMeters = NOISE_STD, rangingPeriodSeconds = 0.2)
        )
        for (accessPoint in plan.accessPoints) {
            val e = errorsOf(noisy, accessPoint.id)
            assertEquals(LONG_EPOCHS, e.size)
            assertEquals(
                offsets.getValue(accessPoint.id), e.average(),
                SIGMAS * NOISE_STD / sqrt(e.size.toDouble())
            )
        }
    }

    @Test
    fun simulate_fixedOffsets_areHonoured() {
        val trajectory = Trajectories.staticFlat(100.0)
        val plan = FloorPlans.office()
        val fixed = mapOf("ap-2" to -0.3, "ap-4" to 3.5)

        val drawn = RttRangeSimulator.simulate(trajectory, plan, RttErrorModel(noiseStdMeters = 0.0))
        val ranges = RttRangeSimulator.simulate(
            trajectory, plan, RttErrorModel(noiseStdMeters = 0.0, offsets = fixed)
        )

        assertEquals(drawn.size, ranges.size)
        for ((i, range) in ranges.withIndex()) {
            val error = range.distanceMeters - range.trueDistanceMeters
            val offset = fixed[range.accessPointId]
            if (offset != null) {
                assertEquals(offset, error, 1e-9)
            } else {
                // the others keep the offset they draw
                assertEquals(drawn[i].distanceMeters, range.distanceMeters, 0.0)
                assertTrue(error > 0.5 - 1e-9 && error < 2.0 + 1e-9)
            }
        }
    }

    @Test
    fun simulate_timestamps_followThePeriodAndTheLatency() {
        val trajectory = Trajectories.staticFlat(100.2)
        val plan = FloorPlans.office()

        val ranges = RttRangeSimulator.simulate(
            trajectory, plan, RttErrorModel(rangingPeriodSeconds = 0.5, latencySeconds = 0.25)
        )

        // requests at 0, 0.5, ..., 100 s: the one at 100.5 s is past the end
        assertEquals(5 * 201, ranges.size)
        for ((i, range) in ranges.withIndex()) {
            val expected = SensorStreamSimulator.START_TIMESTAMP_NS + (i / 5) * 500_000_000L
            assertEquals(plan.accessPoints[i % 5].id, range.accessPointId)
            assertEquals(expected, range.timestampNs)
            assertEquals(expected + 250_000_000L, range.deliveryTimestampNs)
        }
        assertOrdered(ranges)

        // default latency
        val defaults = RttRangeSimulator.simulate(trajectory, plan)
        assertEquals(5 * 101, defaults.size)
        assertTrue(defaults.all { it.deliveryTimestampNs - it.timestampNs == 100_000_000L })
    }

    @Test
    fun simulate_latencyJitter_staysInsideAndFillsItsRange() {
        val ranges = RttRangeSimulator.simulate(
            Trajectories.staticFlat(2000.0), FloorPlans.office(),
            RttErrorModel(
                rangingPeriodSeconds = 0.2, latencySeconds = 0.1, latencyJitterSeconds = 0.05
            )
        )

        val latencies = ranges.map { it.deliveryTimestampNs - it.timestampNs }
        assertEquals(5 * 10_001, latencies.size)
        assertTrue(latencies.all { it in 50_000_000L..150_000_000L })
        // uniform: the extremes of 50,005 draws are within 1% of the limits, and the mean is
        // the latency (standard deviation of a uniform of half-width h: h / √3)
        assertTrue(latencies.min() < 51_000_000L)
        assertTrue(latencies.max() > 149_000_000L)
        assertEquals(
            1.0e8, latencies.average(), SIGMAS * 5.0e7 / sqrt(3.0 * latencies.size)
        )
        assertOrdered(ranges)

        // the jitter can be as large as the latency: delivery is never before the measurement
        val full = RttRangeSimulator.simulate(
            Trajectories.staticFlat(2000.0), FloorPlans.office(),
            RttErrorModel(
                rangingPeriodSeconds = 0.2, latencySeconds = 0.1, latencyJitterSeconds = 0.1
            )
        )
        assertTrue(full.all { it.deliveryTimestampNs - it.timestampNs in 0L..200_000_000L })
    }

    @Test
    fun simulate_dropouts_shareIsTheProbability() {
        val trajectory = Trajectories.staticFlat(LONG_SECONDS)
        val p = 0.2
        val requests = 5 * LONG_EPOCHS

        val ranges = RttRangeSimulator.simulate(
            trajectory, FloorPlans.office(),
            noErrors(0.2, noiseStdMeters = NOISE_STD, dropoutProbability = p)
        )

        // binomial: the count has a standard deviation √(n p (1 − p))
        assertEquals(
            requests * (1.0 - p), ranges.size.toDouble(), SIGMAS * sqrt(requests * p * (1.0 - p))
        )
        assertOrdered(ranges)

        // a dropout removes ranges but does not change the others
        val all = RttRangeSimulator.simulate(
            trajectory, FloorPlans.office(), noErrors(0.2, noiseStdMeters = NOISE_STD)
        )
        assertEquals(requests, all.size)
        val byKey = all.associateBy { it.accessPointId to it.timestampNs }
        for (range in ranges) {
            assertEqualRanges(byKey.getValue(range.accessPointId to range.timestampNs), range)
        }

        // every request dropped
        assertTrue(
            RttRangeSimulator.simulate(
                Trajectories.staticFlat(10.0), FloorPlans.office(),
                RttErrorModel(dropoutProbability = 1.0)
            ).isEmpty()
        )
    }

    @Test
    fun simulate_outliers_areFlaggedPositiveAndWithTheConfiguredShare() {
        val p = 0.05
        val ranges = RttRangeSimulator.simulate(
            Trajectories.staticFlat(LONG_SECONDS), FloorPlans.office(),
            noErrors(
                0.2, outlierProbability = p, outlierMinMeters = 4.0, outlierMaxMeters = 12.0
            )
        )

        val n = ranges.size
        val outliers = ranges.filter { it.outlier }
        assertEquals(n * p, outliers.size.toDouble(), SIGMAS * sqrt(n * p * (1.0 - p)))
        for (range in ranges) {
            val error = range.distanceMeters - range.trueDistanceMeters
            if (range.outlier) {
                assertTrue(error >= 4.0 - 1e-9 && error <= 12.0 + 1e-9)
            } else {
                assertEquals(0.0, error, 0.0)
            }
        }
        // uniform between the limits: mean at the middle, standard deviation (max − min) / √12
        val sizes = outliers.map { it.distanceMeters - it.trueDistanceMeters }
        assertEquals(8.0, sizes.average(), SIGMAS * 8.0 / sqrt(12.0 * sizes.size))
        assertTrue(sizes.min() < 4.1)
        assertTrue(sizes.max() > 11.9)
    }

    @Test
    fun simulate_accessPointBeyondMaxRange_givesNoRange() {
        // 30 m to the east from the origin of the office, with a reach of 10 m
        val trajectory = Trajectories.moveAndStop(30.0, 60.0, duration = 60.0)
        val plan = FloorPlans.office()
        val errors = RttErrorModel(maxRangeMeters = 10.0, rangingPeriodSeconds = 0.5)

        val ranges = RttRangeSimulator.simulate(trajectory, plan, errors)

        assertTrue(ranges.all { it.trueDistanceMeters <= 10.0 })
        var expected = 0
        var outOfRange = 0
        for (k in 0..120) {
            val position = trajectory.truthAt(k * 0.5).positionEnu
            for (accessPoint in plan.accessPoints) {
                // the map frame of the office is the ENU frame
                if (distance(position, accessPoint.positionMap) <= 10.0) expected++ else outOfRange++
            }
        }
        assertEquals(expected, ranges.size)
        assertTrue(expected > 100)
        assertTrue(outOfRange > 100)
        assertOrdered(ranges)

        // with the default reach every access point of the office is in range all the time
        assertEquals(
            5 * 121,
            RttRangeSimulator.simulate(
                trajectory, plan, RttErrorModel(rangingPeriodSeconds = 0.5)
            ).size
        )
    }

    @Test
    fun simulate_nonLineOfSight_biasIsNotNegativeAndItsShareMatchesTheDurations() {
        val plan = singleAccessPoint()
        for (period in doubleArrayOf(0.5, 2.0)) {
            val ranges = RttRangeSimulator.simulate(
                Trajectories.staticFlat(NLOS_SECONDS), plan,
                noErrors(
                    period,
                    meanLineOfSightSeconds = MEAN_LOS,
                    meanNonLineOfSightSeconds = MEAN_NLOS,
                    nlosBiasMeanMeters = 1.0,
                    nlosBiasStdMeters = 1.0,
                    nlosCorrelationSeconds = 5.0
                )
            )

            var obstructed = 0
            var clipped = 0
            var transitions = 0
            for ((i, range) in ranges.withIndex()) {
                val error = range.distanceMeters - range.trueDistanceMeters
                if (range.nonLineOfSight) {
                    obstructed++
                    assertTrue(error >= 0.0)
                    if (error == 0.0) clipped++
                } else {
                    assertEquals(0.0, error, 0.0)
                }
                if (i > 0 && range.nonLineOfSight != ranges[i - 1].nonLineOfSight) transitions++
            }
            // The share of time without line of sight is π = N / (L + N). The indicator has an
            // autocovariance π (1 − π) e^(−λ |t|), λ = 1 / L + 1 / N, so its mean over a time T
            // has a variance of about 2 π (1 − π) / (λ T).
            val share = MEAN_NLOS / (MEAN_LOS + MEAN_NLOS)
            val rate = 1.0 / MEAN_LOS + 1.0 / MEAN_NLOS
            val tolerance = SIGMAS * sqrt(2.0 * share * (1.0 - share) / (rate * NLOS_SECONDS))
            assertEquals(share, obstructed.toDouble() / ranges.size, tolerance)
            // the mean is one standard deviation above 0, so about 16% of the biases are clipped
            assertEquals(0.1587, clipped.toDouble() / obstructed, 0.03)
            // A cycle lasts L + N on average and has two transitions; fewer are seen when the
            // period hides short visits, so only the order of magnitude is checked.
            val cycles = NLOS_SECONDS / (MEAN_LOS + MEAN_NLOS)
            assertTrue(transitions > cycles && transitions < 2.2 * cycles)
        }
    }

    @Test
    fun simulate_nonLineOfSightDisabled_isNeverFlagged() {
        val ranges = RttRangeSimulator.simulate(
            Trajectories.staticFlat(2000.0), FloorPlans.office(),
            noErrors(0.2, meanNonLineOfSightSeconds = 0.0, nlosBiasMeanMeters = 5.0)
        )

        assertEquals(5 * 10_001, ranges.size)
        assertTrue(ranges.none { it.nonLineOfSight })
        assertTrue(ranges.all { it.distanceMeters == it.trueDistanceMeters })
    }

    @Test
    fun simulate_nonLineOfSightBias_isGaussMarkovWithTheConfiguredCorrelation() {
        // Practically always obstructed, and a mean so far from 0 that the bias is never
        // clipped: the bias minus its mean is the Gauss-Markov term.
        for (period in doubleArrayOf(0.5, 1.0)) {
            val ranges = RttRangeSimulator.simulate(
                Trajectories.staticFlat(GM_SAMPLES * period), singleAccessPoint(),
                noErrors(
                    period,
                    meanLineOfSightSeconds = 1e-6,
                    meanNonLineOfSightSeconds = 1e9,
                    nlosBiasMeanMeters = GM_MEAN,
                    nlosBiasStdMeters = GM_STD,
                    nlosCorrelationSeconds = GM_TAU
                )
            )

            assertTrue(ranges.all { it.nonLineOfSight })
            val g = DoubleArray(ranges.size) {
                ranges[it].distanceMeters - ranges[it].trueDistanceMeters - GM_MEAN
            }
            assertGaussMarkov(g, period)
        }
    }

    @Test
    fun gaussMarkovStep_isStationaryWithAutocorrelationOfOneOverEAtTheCorrelationTime() {
        for (dt in doubleArrayOf(0.2, 0.5, 1.0)) {
            val random = Random(7)
            val g = DoubleArray(GM_SAMPLES)
            g[0] = GM_STD * random.nextGaussian()
            for (i in 1 until GM_SAMPLES) {
                g[i] = RttRangeSimulator.gaussMarkovStep(
                    g[i - 1], dt, GM_STD, GM_TAU, random.nextGaussian()
                )
            }
            assertGaussMarkov(g, dt)
        }
    }

    @Test
    fun gaussMarkovStep_limits_areWhiteNoiseAndNoChange() {
        // φ = e^(−1): g ← φ g + σ √(1 − φ²) w
        val phi = exp(-1.0)
        assertEquals(
            phi * 2.0 + 3.0 * sqrt(1.0 - phi * phi) * 0.5,
            RttRangeSimulator.gaussMarkovStep(2.0, 4.0, 3.0, 4.0, 0.5),
            1e-12
        )
        // no correlation time: white, the previous value is forgotten
        assertEquals(1.5, RttRangeSimulator.gaussMarkovStep(2.0, 1.0, 3.0, 0.0, 0.5), 0.0)
        // no time: unchanged
        assertEquals(2.0, RttRangeSimulator.gaussMarkovStep(2.0, 0.0, 3.0, 4.0, 0.5), 0.0)
    }

    @Test
    fun simulate_sameSeed_givesTheSameList() {
        val trajectory = walk()
        val plan = FloorPlans.office()
        val errors = allErrors()

        val first = RttRangeSimulator.simulate(trajectory, plan, errors, seed = 5)
        val second = RttRangeSimulator.simulate(trajectory, plan, errors, seed = 5)
        val other = RttRangeSimulator.simulate(trajectory, plan, errors, seed = 6)

        assertTrue(first.size > 100)
        assertEquals(first.size, second.size)
        for (i in first.indices) {
            assertEqualRanges(first[i], second[i])
        }
        assertOrdered(first)
        // every term is exercised by this model
        assertTrue(first.any { it.nonLineOfSight })
        assertTrue(first.any { it.outlier })
        assertTrue(first.size < 5 * ((trajectory.durationSeconds / 0.5).toInt() + 1))
        // another seed gives other ranges
        assertNotEquals(
            first.map { it.distanceMeters }.take(20), other.map { it.distanceMeters }.take(20)
        )
        // the default seed is 1
        val implicit = RttRangeSimulator.simulate(trajectory, plan, errors)
        val explicit = RttRangeSimulator.simulate(trajectory, plan, errors, seed = 1)
        assertEquals(implicit.size, explicit.size)
        for (i in implicit.indices) {
            assertEqualRanges(implicit[i], explicit[i])
        }
    }

    @Test
    fun simulate_accessPointRemoved_othersKeepTheirRanges() {
        val trajectory = walk()
        val plan = FloorPlans.office()
        val errors = allErrors()
        val all = RttRangeSimulator.simulate(trajectory, plan, errors, seed = 3)

        // remove the first, one in the middle and the last
        for (removed in listOf("ap-1", "ap-3", "ap-5")) {
            val reduced = FloorPlan(plan.frame, plan.accessPoints.filter { it.id != removed })

            val ranges = RttRangeSimulator.simulate(trajectory, reduced, errors, seed = 3)

            val expected = all.filter { it.accessPointId != removed }
            assertTrue(expected.size < all.size)
            assertEquals(expected.size, ranges.size)
            for (i in expected.indices) {
                assertEqualRanges(expected[i], ranges[i])
            }
        }
    }

    @Test
    fun simulate_accessPoints_haveIndependentErrors() {
        // The correlation of the noise of two access points is 0: its estimate from n pairs has
        // a standard deviation of 1 / √n.
        val ranges = RttRangeSimulator.simulate(
            Trajectories.staticFlat(LONG_SECONDS), FloorPlans.office(),
            noErrors(0.2, noiseStdMeters = NOISE_STD)
        )
        val ids = FloorPlans.office().accessPoints.map { it.id }
        for (i in ids.indices) {
            for (j in i + 1 until ids.size) {
                val a = errorsOf(ranges, ids[i])
                val b = errorsOf(ranges, ids[j])
                var sum = 0.0
                for (k in a.indices) {
                    sum += a[k] * b[k]
                }
                val correlation = sum / a.size / (NOISE_STD * NOISE_STD)
                assertEquals(0.0, correlation, SIGMAS / sqrt(a.size.toDouble()))
            }
        }
    }

    @Test
    fun simulate_planWithoutAccessPoints_isEmpty() {
        val plan = FloorPlan(MapFrame(doubleArrayOf(0.0, 0.0, 0.0)), emptyList())

        assertTrue(RttRangeSimulator.simulate(Trajectories.staticFlat(10.0), plan).isEmpty())
    }

    /**
     * Error model in which every term is off unless given: no noise, no offset, no obstruction,
     * no outliers and no dropouts.
     */
    @Suppress("LongParameterList")
    private fun noErrors(
        rangingPeriodSeconds: Double,
        noiseStdMeters: Double = 0.0,
        meanLineOfSightSeconds: Double = 30.0,
        meanNonLineOfSightSeconds: Double = 0.0,
        nlosBiasMeanMeters: Double = 0.0,
        nlosBiasStdMeters: Double = 0.0,
        nlosCorrelationSeconds: Double = 0.0,
        outlierProbability: Double = 0.0,
        outlierMinMeters: Double = 5.0,
        outlierMaxMeters: Double = 20.0,
        dropoutProbability: Double = 0.0,
        reportedStdFactor: Double = 1.0
    ) = RttErrorModel(
        noiseStdMeters = noiseStdMeters,
        offsetMinMeters = 0.0,
        offsetMaxMeters = 0.0,
        meanLineOfSightSeconds = meanLineOfSightSeconds,
        meanNonLineOfSightSeconds = meanNonLineOfSightSeconds,
        nlosBiasMeanMeters = nlosBiasMeanMeters,
        nlosBiasStdMeters = nlosBiasStdMeters,
        nlosCorrelationSeconds = nlosCorrelationSeconds,
        outlierProbability = outlierProbability,
        outlierMinMeters = outlierMinMeters,
        outlierMaxMeters = outlierMaxMeters,
        dropoutProbability = dropoutProbability,
        rangingPeriodSeconds = rangingPeriodSeconds,
        reportedStdFactor = reportedStdFactor
    )

    /** Error model with every term on, for the determinism tests. */
    private fun allErrors() = RttErrorModel(
        meanLineOfSightSeconds = 10.0,
        meanNonLineOfSightSeconds = 5.0,
        outlierProbability = 0.1,
        dropoutProbability = 0.1,
        maxRangeMeters = 15.0,
        rangingPeriodSeconds = 0.5,
        latencyJitterSeconds = 0.05
    )

    /** Seeded walk of about two minutes around the office of [FloorPlans.office]. */
    private fun walk(): Trajectory {
        val lap = listOf(
            WalkSegment.Straight(14.0), WalkSegment.Turn(PI / 2.0, 1.5),
            WalkSegment.Straight(8.0), WalkSegment.Turn(PI / 2.0, 1.5),
            WalkSegment.Stop(3.0),
            WalkSegment.Straight(14.0), WalkSegment.Turn(PI / 2.0, 1.5),
            WalkSegment.Straight(8.0), WalkSegment.Turn(PI / 2.0, 1.5)
        )
        return WalkingTrajectory(
            lap + lap + lap,
            WalkingParameters(startPositionEnu = doubleArrayOf(2.0, 2.0, 0.0))
        )
    }

    /** Plan with one access point 5 m from the origin, where the static trajectories are. */
    private fun singleAccessPoint() = FloorPlan(
        MapFrame(doubleArrayOf(0.0, 0.0, 0.0)),
        listOf(AccessPoint("only", doubleArrayOf(3.0, 4.0, 0.0)))
    )

    /** Errors (measured minus true distance) of the ranges of one access point, in time order. */
    private fun errorsOf(ranges: List<SimulatedRange>, id: String): DoubleArray =
        ranges.filter { it.accessPointId == id }
            .map { it.distanceMeters - it.trueDistanceMeters }
            .toDoubleArray()

    /**
     * Asserts that a series sampled every [dtSeconds] is a Gauss-Markov process of standard
     * deviation [GM_STD] and correlation time [GM_TAU]: zero mean, variance `σ²` and
     * autocorrelation `e⁻¹` at a lag of one correlation time.
     *
     * With `φ = e^(−Δt / τ)` and `n` samples, the tolerances are [SIGMAS] times the standard
     * deviations of the estimates of an AR(1) process: `σ √((1 + φ) / ((1 − φ) n))` for the mean,
     * `σ² √(2 (1 + φ²) / ((1 − φ²) n))` for the variance and, for the autocorrelation at lag `k`,
     * Bartlett's formula `√(((1 + φ²)(1 − φ^(2k)) / (1 − φ²) − 2 k φ^(2k)) / n)`.
     */
    private fun assertGaussMarkov(g: DoubleArray, dtSeconds: Double) {
        val n = g.size
        val lag = (GM_TAU / dtSeconds).roundToInt()
        val phi = exp(-dtSeconds / GM_TAU)
        val phi2 = phi * phi
        val phi2k = exp(-2.0 * lag * dtSeconds / GM_TAU)

        val mean = g.average()
        var variance = 0.0
        for (value in g) {
            variance += (value - mean) * (value - mean)
        }
        variance /= n
        var covariance = 0.0
        for (i in 0 until n - lag) {
            covariance += (g[i] - mean) * (g[i + lag] - mean)
        }
        covariance /= (n - lag)

        assertEquals(0.0, mean, SIGMAS * GM_STD * sqrt((1.0 + phi) / ((1.0 - phi) * n)))
        assertEquals(
            GM_STD * GM_STD, variance,
            SIGMAS * GM_STD * GM_STD * sqrt(2.0 * (1.0 + phi2) / ((1.0 - phi2) * n))
        )
        val bartlett = sqrt(
            ((1.0 + phi2) * (1.0 - phi2k) / (1.0 - phi2) - 2.0 * lag * phi2k) / n
        )
        assertTrue(bartlett < 0.01)
        assertEquals(exp(-1.0), covariance / variance, SIGMAS * bartlett)
    }

    /** Asserts that the ranges are ordered by measurement time. */
    private fun assertOrdered(ranges: List<SimulatedRange>) {
        for (i in 1 until ranges.size) {
            assertTrue(ranges[i].timestampNs >= ranges[i - 1].timestampNs)
        }
    }

    /** Asserts that two ranges have the same values in every field. */
    private fun assertEqualRanges(expected: SimulatedRange, actual: SimulatedRange) {
        assertEquals(expected.accessPointId, actual.accessPointId)
        assertEquals(expected.timestampNs, actual.timestampNs)
        assertEquals(expected.deliveryTimestampNs, actual.deliveryTimestampNs)
        assertEquals(expected.distanceMeters, actual.distanceMeters, 0.0)
        assertEquals(expected.reportedStdMeters, actual.reportedStdMeters, 0.0)
        assertEquals(expected.trueDistanceMeters, actual.trueDistanceMeters, 0.0)
        assertEquals(expected.nonLineOfSight, actual.nonLineOfSight)
        assertEquals(expected.outlier, actual.outlier)
    }

    /** Standard deviation of a series about its mean. */
    private fun std(values: DoubleArray): Double {
        val mean = values.average()
        var sum = 0.0
        for (value in values) {
            sum += (value - mean) * (value - mean)
        }
        return sqrt(sum / values.size)
    }

    /** Euclidean distance between two positions. */
    private fun distance(a: DoubleArray, b: DoubleArray): Double {
        val dx = a[0] - b[0]
        val dy = a[1] - b[1]
        val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private companion object {
        /** Width of the tolerances, in standard deviations of the estimate. */
        const val SIGMAS = 5.0

        /** White noise of the statistical tests, in meters. */
        const val NOISE_STD = 0.75

        /** Duration of the long static runs, in seconds. */
        const val LONG_SECONDS = 4000.0

        /** Requests of a long static run at a period of 0.2 s. */
        const val LONG_EPOCHS = 20_001

        /** Duration of the obstruction runs, in seconds. */
        const val NLOS_SECONDS = 200_000.0

        /** Mean time with line of sight of the obstruction runs, in seconds. */
        const val MEAN_LOS = 20.0

        /** Mean time without line of sight of the obstruction runs, in seconds. */
        const val MEAN_NLOS = 10.0

        /** Samples of the Gauss-Markov series. */
        const val GM_SAMPLES = 400_000

        /** Mean of the non-line-of-sight bias of the Gauss-Markov runs, in meters. */
        const val GM_MEAN = 20.0

        /** Standard deviation of the Gauss-Markov term, in meters. */
        const val GM_STD = 1.5

        /** Correlation time of the Gauss-Markov term, in seconds. */
        const val GM_TAU = 5.0
    }
}
